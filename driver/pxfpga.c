// SPDX-License-Identifier: GPL-2.0
/*
 * pxfpga: Linux driver for the Pixelflut bitstream on the Catapult v3 "Longs Peak" card (PCI 1172:ca7a, subsystem
 * 1172:0020).
 *
 * The card copies its canvas into a framebuffer in host memory: the FPGA is a PCIe bus master and writes the canvas,
 * over and over, as 32-bit words (bytes B, G, R, 0), pixel (x, y) at word number x + y * width. This driver
 *   - allocates that framebuffer as eight 1 MiB DMA chunks and writes their bus addresses into the card's chunk
 *     table (registers 0x5C0 / 0x5D0 / 0x5E0) and marks the table valid; the card writes only while it is,
 *   - presents it as a V4L2 capture device (XBGR32, width x height from the card's registers, 60 frames per
 *     second: a kernel thread copies the framebuffer into the queued buffer every 1/60 s),
 *   - offers the raw framebuffer as the binary sysfs attribute "framebuffer" of the PCI device (read; any write
 *     clears it),
 *   - exposes the two Avalon I2C masters as Linux I2C adapters (bus 1: retimer and QSFP module, bus 2: board
 *     sensors) and the FPGA's temperature sensing diode as hwmon "catapult_fpga".
 * Userspace keeps access to the configuration registers through BAR0 (sysfs resource0, tools/pixelflut.py).
 */
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/i2c.h>
#include <linux/hwmon.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/hrtimer.h>
#include <linux/dma-mapping.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#define DRV_NAME "pxfpga"
#define MAGIC_OFF 0x10
#define MAGIC_VAL 0xCA7A0001u
#define SYSID_OFF 0x40
#define REG_TSD   0x180
#define REG_I2C1  0x200		/* bus 1: retimer, QSFP */
#define REG_I2C2  0x300		/* bus 2: sensors */
#define REG_WIDTH 0x540
#define REG_HEIGHT 0x550
#define REG_DMALO 0x5C0
#define REG_DMAHI 0x5D0
#define REG_PXCTL 0x500		/* [4] canvas writer enable (the configuration tool sets it) */
#define REG_DMASET 0x5E0	/* [8] chunk table valid (the card writes only then), [4] toggle = write the chunk address, [2:0] chunk */
#define DMASET_VALID 0x100
#define I2C_CLK_HZ 100000000
#define NCHUNK 8
#define CHUNK_SIZE (1u << 20)
#define FB_SIZE (NCHUNK * CHUNK_SIZE)
#define FPS 60

/* Avalon I2C master CSR, 32-bit word offsets */
#define I2C_TFR_CMD   0x00
#define I2C_RX_DATA   0x04
#define I2C_CTRL      0x08
#define I2C_ISER      0x0C
#define I2C_ISR       0x10
#define I2C_STATUS    0x14
#define I2C_TFR_LVL   0x18
#define I2C_RX_LVL    0x1C
#define I2C_SCL_LOW   0x20
#define I2C_SCL_HIGH  0x24
#define I2C_SDA_HOLD  0x28
#define CMD_STA  BIT(9)
#define CMD_STO  BIT(8)
#define ISR_NACK BIT(2)
#define ISR_ARB  BIT(3)
#define ISR_RXOV BIT(4)
#define ISR_ERR  (ISR_NACK | ISR_ARB | ISR_RXOV)
#define FIFO_DEPTH 16


struct px_i2c {
	struct i2c_adapter adap;
	void __iomem *regs;
	const char *label;
};

struct px_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct px_dev {
	struct pci_dev *pdev;
	void __iomem *bar;
	struct px_i2c i2c[2];
	struct i2c_client *client;
	/* framebuffer */
	void *chunk[NCHUNK];
	dma_addr_t chunk_dma[NCHUNK];
	/* V4L2 */
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct vb2_queue vq;
	struct mutex lock;		/* serialises ioctls and the queue */
	spinlock_t qlock;		/* protects bufs */
	struct list_head bufs;
	struct task_struct *thread;
	u32 width, height, seq;
};

/* ---------------- I2C master, polled ---------------- */
static inline u32 i2c_rd(struct px_i2c *c, u32 off) { return ioread32(c->regs + off); }
static inline void i2c_wr(struct px_i2c *c, u32 off, u32 v) { iowrite32(v, c->regs + off); }

static int px_i2c_wait_tfr_space(struct px_i2c *c)
{
	unsigned long t = jiffies + msecs_to_jiffies(200);
	while (i2c_rd(c, I2C_TFR_LVL) >= FIFO_DEPTH - 1) {
		if (time_after(jiffies, t)) return -ETIMEDOUT;
		usleep_range(20, 50);
	}
	return 0;
}

static void px_i2c_drain(struct px_i2c *c, u8 **dst, int *left)
{
	while (i2c_rd(c, I2C_RX_LVL)) {
		u8 v = i2c_rd(c, I2C_RX_DATA) & 0xff;
		if (*left > 0) { *(*dst)++ = v; (*left)--; }
	}
}

static int px_i2c_wait_idle(struct px_i2c *c, u8 **dst, int *left)
{
	unsigned long t = jiffies + msecs_to_jiffies(300), tb = jiffies + msecs_to_jiffies(20);
	for (;;) {
		px_i2c_drain(c, dst, left);
		if (i2c_rd(c, I2C_TFR_LVL) == 0 && (!(i2c_rd(c, I2C_STATUS) & 1) || time_after(jiffies, tb)))
			break;
		if (time_after(jiffies, t)) return -ETIMEDOUT;
		usleep_range(20, 50);
	}
	px_i2c_drain(c, dst, left);
	return 0;
}

static int px_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs, int num)
{
	struct px_i2c *c = i2c_get_adapdata(adap);
	int i, j, ret;
	u32 isr;

	while (i2c_rd(c, I2C_RX_LVL)) i2c_rd(c, I2C_RX_DATA);
	i2c_wr(c, I2C_ISR, ISR_ERR);
	for (i = 0; i < num; i++) {
		struct i2c_msg *m = &msgs[i];
		bool last_msg = (i == num - 1);
		u8 *dst = m->buf;
		int left = (m->flags & I2C_M_RD) ? m->len : 0;

		if (m->flags & I2C_M_TEN) return -EOPNOTSUPP;
		ret = px_i2c_wait_tfr_space(c);
		if (ret) return ret;
		i2c_wr(c, I2C_TFR_CMD, CMD_STA | (m->addr << 1) | ((m->flags & I2C_M_RD) ? 1 : 0));
		if (m->len == 0) {		/* quick command (probe): STOP right after the address */
			ret = px_i2c_wait_tfr_space(c);
			if (ret) return ret;
			i2c_wr(c, I2C_TFR_CMD, CMD_STO);
		}
		for (j = 0; j < m->len; j++) {
			u32 cmd = (last_msg && j == m->len - 1) ? CMD_STO : 0;
			if (m->flags & I2C_M_RD) px_i2c_drain(c, &dst, &left);
			ret = px_i2c_wait_tfr_space(c);
			if (ret) return ret;
			i2c_wr(c, I2C_TFR_CMD, cmd | ((m->flags & I2C_M_RD) ? 0 : m->buf[j]));
		}
		if (m->flags & I2C_M_RD) {
			ret = px_i2c_wait_idle(c, &dst, &left);
			if (ret) return ret;
			isr = i2c_rd(c, I2C_ISR);
			if (isr & ISR_ERR) { i2c_wr(c, I2C_ISR, isr & ISR_ERR); return (isr & ISR_NACK) ? -ENXIO : -EIO; }
			if (left) return -EIO;
		}
	}
	ret = px_i2c_wait_idle(c, NULL, &(int){0});
	if (ret) return ret;
	isr = i2c_rd(c, I2C_ISR);
	if (isr & ISR_ERR) { i2c_wr(c, I2C_ISR, isr & ISR_ERR); return (isr & ISR_NACK) ? -ENXIO : -EIO; }
	return num;
}

static u32 px_i2c_func(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
}

static const struct i2c_algorithm px_i2c_algo = { .master_xfer = px_i2c_xfer, .functionality = px_i2c_func };

static int px_i2c_add(struct px_dev *cd, int idx, unsigned int off, const char *label)
{
	struct px_i2c *c = &cd->i2c[idx];
	u32 hz = I2C_CLK_HZ, half = hz / 100000 / 2;

	c->regs = cd->bar + off;
	c->label = label;
	i2c_wr(c, I2C_CTRL, 0);
	i2c_wr(c, I2C_SCL_LOW, half);
	i2c_wr(c, I2C_SCL_HIGH, half);
	i2c_wr(c, I2C_SDA_HOLD, hz / 1000000 * 3);	/* ~300 ns */
	i2c_wr(c, I2C_ISER, 0);
	i2c_wr(c, I2C_ISR, ISR_ERR);
	i2c_wr(c, I2C_CTRL, 1);

	c->adap.owner = THIS_MODULE;
	c->adap.algo = &px_i2c_algo;
	c->adap.dev.parent = &cd->pdev->dev;
	c->adap.timeout = msecs_to_jiffies(500);
	snprintf(c->adap.name, sizeof(c->adap.name), "pixelflut %s", label);
	i2c_set_adapdata(&c->adap, c);
	return i2c_add_adapter(&c->adap);
}

/* ---------------- FPGA temperature sensing diode ---------------- */
static umode_t tsd_is_visible(const void *d, enum hwmon_sensor_types t, u32 attr, int ch) { return 0444; }
static int tsd_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int ch, long *val)
{
	struct px_dev *cd = dev_get_drvdata(dev);
	u32 raw;
	if (type != hwmon_temp || attr != hwmon_temp_input) return -EOPNOTSUPP;
	raw = ioread32(cd->bar + REG_TSD) & 0x3ff;
	*val = (long)raw * 693 * 1000 / 1024 - 265000;	/* Arria 10 TSD: T = raw * 693 / 1024 - 265 degC */
	return 0;
}
static const struct hwmon_channel_info *const tsd_info[] = { HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT), NULL };
static const struct hwmon_ops tsd_ops = { .is_visible = tsd_is_visible, .read = tsd_read };
static const struct hwmon_chip_info tsd_chip = { .ops = &tsd_ops, .info = tsd_info };


/* ---------------- framebuffer ---------------- */
static void px_fb_copy(struct px_dev *pd, void *dst, size_t off, size_t len)
{
	while (len) {
		size_t c = off / CHUNK_SIZE, o = off % CHUNK_SIZE, n = min_t(size_t, len, CHUNK_SIZE - o);

		memcpy(dst, pd->chunk[c] + o, n);
		dst += n;
		off += n;
		len -= n;
	}
}

static void px_fb_clear(struct px_dev *pd)
{
	int i;

	for (i = 0; i < NCHUNK; i++)
		memset(pd->chunk[i], 0, CHUNK_SIZE);
}

static ssize_t framebuffer_read(struct file *f, struct kobject *kobj, const struct bin_attribute *attr, char *buf, loff_t off, size_t count)
{
	struct px_dev *pd = dev_get_drvdata(kobj_to_dev(kobj));

	if (off >= FB_SIZE)
		return 0;
	count = min_t(size_t, count, FB_SIZE - off);
	px_fb_copy(pd, buf, off, count);
	return count;
}

static ssize_t framebuffer_write(struct file *f, struct kobject *kobj, const struct bin_attribute *attr, char *buf, loff_t off, size_t count)
{
	px_fb_clear(dev_get_drvdata(kobj_to_dev(kobj)));
	return count;
}
static const BIN_ATTR_RW(framebuffer, FB_SIZE);

static void px_fb_free(struct px_dev *pd)
{
	int i;

	/* stop the card before the memory goes away: table invalid, writer off, then wait for writes in flight */
	iowrite32(0x17, pd->bar + REG_DMASET);
	iowrite32(ioread32(pd->bar + REG_PXCTL) & ~0x10u, pd->bar + REG_PXCTL);
	msleep(50);
	for (i = 0; i < NCHUNK; i++)
		if (pd->chunk[i])
			dma_free_coherent(&pd->pdev->dev, CHUNK_SIZE, pd->chunk[i], pd->chunk_dma[i]);
}

static int px_fb_alloc(struct px_dev *pd)
{
	int i;

	iowrite32(0, pd->bar + REG_DMASET);
	for (i = 0; i < NCHUNK; i++) {
		pd->chunk[i] = dma_alloc_coherent(&pd->pdev->dev, CHUNK_SIZE, &pd->chunk_dma[i], GFP_KERNEL);
		if (!pd->chunk[i])
			return -ENOMEM;
		memset(pd->chunk[i], 0, CHUNK_SIZE);
	}
	for (i = 0; i < NCHUNK; i++) {
		iowrite32(lower_32_bits(pd->chunk_dma[i]), pd->bar + REG_DMALO);
		iowrite32(upper_32_bits(pd->chunk_dma[i]), pd->bar + REG_DMAHI);
		iowrite32(i, pd->bar + REG_DMASET);		/* each toggle of bit 4 writes the entry */
		iowrite32(i | 0x10, pd->bar + REG_DMASET);
	}
	iowrite32(DMASET_VALID | 0x17, pd->bar + REG_DMASET);
	return 0;
}

/* ---------------- V4L2 capture ---------------- */
static void px_get_size(struct px_dev *pd)
{
	u32 w = ioread32(pd->bar + REG_WIDTH) & 0xffff, h = ioread32(pd->bar + REG_HEIGHT) & 0xffff;

	if (!w || !h || (u64)w * h * 4 > FB_SIZE) {
		w = 1920;
		h = 1080;
	}
	pd->width = w;
	pd->height = h;
}

static int px_thread(void *data)
{
	struct px_dev *pd = data;
	ktime_t next = ktime_get();

	while (!kthread_should_stop()) {
		struct px_buf *b = NULL;
		unsigned long flags;

		spin_lock_irqsave(&pd->qlock, flags);
		if (!list_empty(&pd->bufs)) {
			b = list_first_entry(&pd->bufs, struct px_buf, list);
			list_del(&b->list);
		}
		spin_unlock_irqrestore(&pd->qlock, flags);
		if (b) {
			size_t size = (size_t)pd->width * pd->height * 4;

			px_fb_copy(pd, vb2_plane_vaddr(&b->vb.vb2_buf, 0), 0, size);
			vb2_set_plane_payload(&b->vb.vb2_buf, 0, size);
			b->vb.vb2_buf.timestamp = ktime_get_ns();
			b->vb.sequence = pd->seq;
			b->vb.field = V4L2_FIELD_NONE;
			vb2_buffer_done(&b->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		pd->seq++;
		next = ktime_add_ns(next, NSEC_PER_SEC / FPS);
		if (ktime_before(next, ktime_get()))
			next = ktime_get();
		set_current_state(TASK_INTERRUPTIBLE);
		schedule_hrtimeout(&next, HRTIMER_MODE_ABS);
	}
	return 0;
}

static int px_queue_setup(struct vb2_queue *q, unsigned int *nbuffers, unsigned int *nplanes, unsigned int sizes[], struct device *alloc_devs[])
{
	struct px_dev *pd = vb2_get_drv_priv(q);
	unsigned int size = pd->width * pd->height * 4;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int px_buf_prepare(struct vb2_buffer *vb)
{
	struct px_dev *pd = vb2_get_drv_priv(vb->vb2_queue);

	return vb2_plane_size(vb, 0) < pd->width * pd->height * 4 ? -EINVAL : 0;
}

static void px_buf_queue(struct vb2_buffer *vb)
{
	struct px_dev *pd = vb2_get_drv_priv(vb->vb2_queue);
	struct px_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct px_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&pd->qlock, flags);
	list_add_tail(&b->list, &pd->bufs);
	spin_unlock_irqrestore(&pd->qlock, flags);
}

static void px_return_bufs(struct px_dev *pd, enum vb2_buffer_state state)
{
	struct px_buf *b, *t;
	unsigned long flags;

	spin_lock_irqsave(&pd->qlock, flags);
	list_for_each_entry_safe(b, t, &pd->bufs, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&pd->qlock, flags);
}

static int px_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct px_dev *pd = vb2_get_drv_priv(q);

	pd->seq = 0;
	pd->thread = kthread_run(px_thread, pd, DRV_NAME);
	if (IS_ERR(pd->thread)) {
		int ret = PTR_ERR(pd->thread);

		pd->thread = NULL;
		px_return_bufs(pd, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	return 0;
}

static void px_stop_streaming(struct vb2_queue *q)
{
	struct px_dev *pd = vb2_get_drv_priv(q);

	if (pd->thread)
		kthread_stop(pd->thread);
	pd->thread = NULL;
	px_return_bufs(pd, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops px_vb2_ops = {
	.queue_setup = px_queue_setup,
	.buf_prepare = px_buf_prepare,
	.buf_queue = px_buf_queue,
	.start_streaming = px_start_streaming,
	.stop_streaming = px_stop_streaming,
};

static int px_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Pixelflut FPGA canvas", sizeof(cap->card));
	return 0;
}

static void px_fill_fmt(struct px_dev *pd, struct v4l2_format *f)
{
	struct v4l2_pix_format *p = &f->fmt.pix;

	p->width = pd->width;
	p->height = pd->height;
	p->pixelformat = V4L2_PIX_FMT_XBGR32;	/* bytes B, G, R, x */
	p->field = V4L2_FIELD_NONE;
	p->bytesperline = pd->width * 4;
	p->sizeimage = pd->width * pd->height * 4;
	p->colorspace = V4L2_COLORSPACE_SRGB;
}

static int px_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_XBGR32;
	return 0;
}

static int px_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	px_fill_fmt(video_drvdata(file), f);
	return 0;
}

static int px_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct px_dev *pd = video_drvdata(file);

	if (!vb2_is_busy(&pd->vq))
		px_get_size(pd);	/* the canvas size is whatever the card is configured to */
	px_fill_fmt(pd, f);
	return 0;
}

static int px_enum_input(struct file *file, void *priv, struct v4l2_input *i)
{
	if (i->index)
		return -EINVAL;
	i->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(i->name, "canvas", sizeof(i->name));
	return 0;
}

static int px_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int px_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int px_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *s)
{
	struct px_dev *pd = video_drvdata(file);

	if (s->index || s->pixel_format != V4L2_PIX_FMT_XBGR32)
		return -EINVAL;
	s->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	s->discrete.width = pd->width;
	s->discrete.height = pd->height;
	return 0;
}

static int px_enum_frameintervals(struct file *file, void *priv, struct v4l2_frmivalenum *iv)
{
	if (iv->index || iv->pixel_format != V4L2_PIX_FMT_XBGR32)
		return -EINVAL;
	iv->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	iv->discrete.numerator = 1;
	iv->discrete.denominator = FPS;
	return 0;
}

static int px_g_parm(struct file *file, void *priv, struct v4l2_streamparm *p)
{
	if (p->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	p->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	p->parm.capture.timeperframe.numerator = 1;
	p->parm.capture.timeperframe.denominator = FPS;
	p->parm.capture.readbuffers = 2;
	return 0;
}

static const struct v4l2_ioctl_ops px_ioctl_ops = {
	.vidioc_querycap = px_querycap,
	.vidioc_enum_fmt_vid_cap = px_enum_fmt,
	.vidioc_g_fmt_vid_cap = px_g_fmt,
	.vidioc_s_fmt_vid_cap = px_s_fmt,
	.vidioc_try_fmt_vid_cap = px_s_fmt,
	.vidioc_enum_input = px_enum_input,
	.vidioc_g_input = px_g_input,
	.vidioc_s_input = px_s_input,
	.vidioc_enum_framesizes = px_enum_framesizes,
	.vidioc_enum_frameintervals = px_enum_frameintervals,
	.vidioc_g_parm = px_g_parm,
	.vidioc_s_parm = px_g_parm,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations px_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static int px_video_register(struct px_dev *pd)
{
	struct vb2_queue *q = &pd->vq;
	struct video_device *vd = &pd->vdev;
	int ret;

	mutex_init(&pd->lock);
	spin_lock_init(&pd->qlock);
	INIT_LIST_HEAD(&pd->bufs);
	px_get_size(pd);
	ret = v4l2_device_register(&pd->pdev->dev, &pd->v4l2);
	if (ret)
		return ret;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF | VB2_READ;
	q->drv_priv = pd;
	q->buf_struct_size = sizeof(struct px_buf);
	q->ops = &px_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &pd->lock;
	ret = vb2_queue_init(q);
	if (ret)
		goto err;
	strscpy(vd->name, "pixelflut canvas", sizeof(vd->name));
	vd->fops = &px_fops;
	vd->ioctl_ops = &px_ioctl_ops;
	vd->release = video_device_release_empty;
	vd->v4l2_dev = &pd->v4l2;
	vd->queue = q;
	vd->lock = &pd->lock;
	vd->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	video_set_drvdata(vd, pd);
	ret = video_register_device(vd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err;
	dev_info(&pd->pdev->dev, "canvas %ux%u at %s\n", pd->width, pd->height, video_device_node_name(vd));
	return 0;
err:
	v4l2_device_unregister(&pd->v4l2);
	return ret;
}

/* ---------------- PCI ---------------- */
static int px_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	static const unsigned int i2c_off[2] = { REG_I2C2, REG_I2C1 };
	static const char *const i2c_label[2] = { "bus 2 sensors", "bus 1 retimer/QSFP" };
	struct i2c_board_info bi = { .addr = 0x4c, .type = "tmp411" };
	struct device *h;
	struct px_dev *pd;
	u32 magic;
	int i, ret;

	pd = devm_kzalloc(&pdev->dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;
	pd->pdev = pdev;
	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pd->bar = pcim_iomap_region(pdev, 0, DRV_NAME);
	if (IS_ERR(pd->bar))
		return PTR_ERR(pd->bar);
	magic = ioread32(pd->bar + MAGIC_OFF);
	if (magic != MAGIC_VAL) {
		dev_err(&pdev->dev, "bad magic 0x%08x\n", magic);
		return -ENODEV;
	}
	dev_info(&pdev->dev, "pixelflut bitstream, sysid 0x%08x\n", ioread32(pd->bar + SYSID_OFF));
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;
	pci_set_master(pdev);
	pci_set_drvdata(pdev, pd);

	ret = px_fb_alloc(pd);
	if (ret)
		goto err_fb;
	for (i = 0; i < 2; i++) {
		ret = px_i2c_add(pd, i, i2c_off[i], i2c_label[i]);
		if (ret)
			goto err_i2c;
	}
	pd->client = i2c_new_client_device(&pd->i2c[0].adap, &bi);
	if (IS_ERR(pd->client))
		pd->client = NULL;
	h = devm_hwmon_device_register_with_info(&pdev->dev, "catapult_fpga", pd, &tsd_chip, NULL);
	if (IS_ERR(h))
		dev_warn(&pdev->dev, "hwmon failed: %ld\n", PTR_ERR(h));
	ret = px_video_register(pd);
	if (ret)
		goto err_client;
	ret = sysfs_create_bin_file(&pdev->dev.kobj, &bin_attr_framebuffer);
	if (ret)
		goto err_video;
	return 0;
err_video:
	video_unregister_device(&pd->vdev);
	v4l2_device_unregister(&pd->v4l2);
err_client:
	if (pd->client)
		i2c_unregister_device(pd->client);
err_i2c:
	while (--i >= 0)
		i2c_del_adapter(&pd->i2c[i].adap);
err_fb:
	px_fb_free(pd);
	return ret;
}

static void px_remove(struct pci_dev *pdev)
{
	struct px_dev *pd = pci_get_drvdata(pdev);

	sysfs_remove_bin_file(&pdev->dev.kobj, &bin_attr_framebuffer);
	video_unregister_device(&pd->vdev);
	v4l2_device_unregister(&pd->v4l2);
	if (pd->client)
		i2c_unregister_device(pd->client);
	i2c_del_adapter(&pd->i2c[1].adap);
	i2c_del_adapter(&pd->i2c[0].adap);
	px_fb_free(pd);
}

static const struct pci_device_id px_ids[] = {
	{ PCI_DEVICE_SUB(0x1172, 0xca7a, 0x1172, 0x0020) },
	{ }
};
MODULE_DEVICE_TABLE(pci, px_ids);

static struct pci_driver px_driver = { .name = DRV_NAME, .id_table = px_ids, .probe = px_probe, .remove = px_remove };
module_pci_driver(px_driver);

MODULE_DESCRIPTION("Pixelflut FPGA (Catapult v3 Longs Peak): host framebuffer, V4L2 capture, I2C adapters, FPGA temperature");
MODULE_LICENSE("GPL");
