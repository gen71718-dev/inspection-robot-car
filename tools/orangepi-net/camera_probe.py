#!/usr/bin/env python3
"""相机验收：纯 V4L2 ioctl，枚举格式并抓 5 帧，不依赖 v4l2-ctl / opencv / ROS。
用法: python3 camera_probe.py [设备路径，默认自动找 UVC 采集节点]
"""
import ctypes
import fcntl
import glob
import mmap
import os
import select
import struct
import sys
import time

VIDEO_CAPTURE = 0x00000001
STREAMING = 0x04000000
MEM_MMAP = 1
FOURCC_YUYV = 0x56595559


def _ioc(d, t, nr, size):
    return (d << 30) | (size << 16) | (ord(t) << 8) | nr


_IOR = 2
_IOWR = 3
_IOW = 1


class Cap(ctypes.Structure):
    _fields_ = [("driver", ctypes.c_char * 16), ("card", ctypes.c_char * 32),
                ("bus_info", ctypes.c_char * 32), ("version", ctypes.c_uint32),
                ("capabilities", ctypes.c_uint32), ("device_caps", ctypes.c_uint32),
                ("reserved", ctypes.c_uint32 * 3)]


class FmtDesc(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("type", ctypes.c_uint32),
                ("flags", ctypes.c_uint32), ("description", ctypes.c_char * 32),
                ("pixelformat", ctypes.c_uint32), ("mbus_code", ctypes.c_uint32),
                ("reserved", ctypes.c_uint32 * 3)]


class FrmsizeEnum(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("pixel_format", ctypes.c_uint32),
                ("type", ctypes.c_uint32), ("u", ctypes.c_uint32 * 6),
                ("reserved", ctypes.c_uint32 * 2)]


class FrmintervalEnum(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("pixel_format", ctypes.c_uint32),
                ("width", ctypes.c_uint32), ("height", ctypes.c_uint32),
                ("type", ctypes.c_uint32), ("u", ctypes.c_uint32 * 6),
                ("reserved", ctypes.c_uint32 * 2)]


class Pix(ctypes.Structure):
    _fields_ = [("width", ctypes.c_uint32), ("height", ctypes.c_uint32),
                ("pixelformat", ctypes.c_uint32), ("field", ctypes.c_uint32),
                ("bytesperline", ctypes.c_uint32), ("sizeimage", ctypes.c_uint32),
                ("colorspace", ctypes.c_uint32), ("priv", ctypes.c_uint32),
                ("flags", ctypes.c_uint32), ("ycbcr_enc", ctypes.c_uint32),
                ("hsv_enc", ctypes.c_uint32), ("quantization", ctypes.c_uint32),
                ("xfer_func", ctypes.c_uint32), ("reserved", ctypes.c_uint32 * 8)]


class Fmt(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("pad", ctypes.c_uint32),
                ("pix", Pix), ("union_pad", ctypes.c_uint8 * 116)]


class ReqBufs(ctypes.Structure):
    _fields_ = [("count", ctypes.c_uint32), ("type", ctypes.c_uint32),
                ("memory", ctypes.c_uint32), ("capabilities", ctypes.c_uint32),
                ("reserved", ctypes.c_uint32)]


class Buffer(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("type", ctypes.c_uint32),
                ("bytesused", ctypes.c_uint32), ("flags", ctypes.c_uint32),
                ("field", ctypes.c_uint32), ("pad", ctypes.c_uint32),
                ("ts_sec", ctypes.c_int64), ("ts_usec", ctypes.c_int64),
                ("tc", ctypes.c_uint8 * 16),
                ("sequence", ctypes.c_uint32), ("memory", ctypes.c_uint32),
                ("m_offset", ctypes.c_uint32), ("m_pad", ctypes.c_uint32),
                ("length", ctypes.c_uint32), ("reserved2", ctypes.c_uint32),
                ("request_fd", ctypes.c_int32)]


REQ_CAP = _ioc(_IOR, 'V', 0, ctypes.sizeof(Cap))
REQ_ENUM_FMT = _ioc(_IOWR, 'V', 2, ctypes.sizeof(FmtDesc))
REQ_G_FMT = _ioc(_IOWR, 'V', 4, ctypes.sizeof(Fmt))
REQ_S_FMT = _ioc(_IOWR, 'V', 5, ctypes.sizeof(Fmt))
REQ_REQBUFS = _ioc(_IOWR, 'V', 8, ctypes.sizeof(ReqBufs))
REQ_QUERYBUF = _ioc(_IOWR, 'V', 9, ctypes.sizeof(Buffer))
REQ_QBUF = _ioc(_IOWR, 'V', 15, ctypes.sizeof(Buffer))
REQ_DQBUF = _ioc(_IOWR, 'V', 17, ctypes.sizeof(Buffer))
REQ_STREAMON = _ioc(1, 'V', 18, 4)
REQ_STREAMOFF = _ioc(1, 'V', 19, 4)
REQ_ENUM_FSIZE = _ioc(_IOWR, 'V', 74, ctypes.sizeof(FrmsizeEnum))
REQ_ENUM_FINT = _ioc(_IOWR, 'V', 75, ctypes.sizeof(FrmintervalEnum))


def ioctl(fd, req, obj):
    buf = bytearray(ctypes.string_at(ctypes.byref(obj), ctypes.sizeof(obj)))
    fcntl.ioctl(fd, req, buf)
    ctypes.memmove(ctypes.byref(obj), bytes(buf), len(buf))


def fourcc(v):
    return struct.pack('<I', v).decode('latin1')


def node_name(dev):
    n = os.path.basename(dev)
    try:
        with open('/sys/class/video4linux/%s/name' % n) as f:
            return f.read().strip()
    except OSError:
        return '?'


def is_capture(dev):
    try:
        fd = os.open(dev, os.O_RDWR)
    except OSError:
        return None
    try:
        cap = Cap()
        ioctl(fd, REQ_CAP, cap)
        caps = cap.device_caps or cap.capabilities
        if (caps & VIDEO_CAPTURE) and (caps & STREAMING):
            return cap
        return None
    except OSError:
        return None
    finally:
        os.close(fd)


def main():
    dev = sys.argv[1] if len(sys.argv) > 1 else None
    if dev is None:
        for cand in sorted(glob.glob('/dev/video*')):
            cap = is_capture(cand)
            if cap is not None:
                dev = cand
                print('NODE %s name=%s card=%s' % (cand, node_name(cand), cap.card.decode('latin1').strip()))
                break
    if dev is None:
        print('FAIL 没有找到 UVC 采集节点（检查 ls /dev/video*、dmesg | grep uvc）')
        return 1

    fd = os.open(dev, os.O_RDWR)
    try:
        cap = Cap()
        ioctl(fd, REQ_CAP, cap)
        print('CAP  0x%08x' % (cap.device_caps or cap.capabilities))

        fmts = []
        i = 0
        while True:
            d = FmtDesc(index=i, type=VIDEO_CAPTURE)
            try:
                ioctl(fd, REQ_ENUM_FMT, d)
            except OSError:
                break
            fmts.append(d.pixelformat)
            print('FMT  %d %s  %s' % (i, fourcc(d.pixelformat), d.description.decode('latin1')))
            j = 0
            while j < 8:
                fs = FrmsizeEnum(index=j, pixel_format=d.pixelformat)
                try:
                    ioctl(fd, REQ_ENUM_FSIZE, fs)
                except OSError:
                    break
                if fs.type == 1:
                    print('     %dx%d' % (fs.u[0], fs.u[1]))
                    k = 0
                    while k < 4:
                        fi = FrmintervalEnum(index=k, pixel_format=d.pixelformat,
                                             width=fs.u[0], height=fs.u[1])
                        try:
                            ioctl(fd, REQ_ENUM_FINT, fi)
                        except OSError:
                            break
                        if fi.type == 1 and fi.u[0]:
                            print('        %.1f fps' % (fi.u[1] / fi.u[0]))
                        k += 1
                elif fs.type == 3:
                    print('     %dx%d step %dx%d' % (fs.u[0], fs.u[1], fs.u[2], fs.u[3]))
                else:
                    print('     type=%d' % fs.type)
                j += 1
            i += 1
        if not fmts:
            print('FAIL 枚举格式为空')
            return 1

        pf = FOURCC_YUYV if FOURCC_YUYV in fmts else fmts[0]
        f = Fmt(type=VIDEO_CAPTURE)
        f.pix.width = 640
        f.pix.height = 480
        f.pix.pixelformat = pf
        f.pix.field = 1
        ioctl(fd, REQ_S_FMT, f)
        print('SET  %dx%d %s bytesperline=%d sizeimage=%d'
              % (f.pix.width, f.pix.height, fourcc(f.pix.pixelformat),
                 f.pix.bytesperline, f.pix.sizeimage))

        rb = ReqBufs(count=4, type=VIDEO_CAPTURE, memory=MEM_MMAP)
        ioctl(fd, REQ_REQBUFS, rb)
        print('BUF  count=%d' % rb.count)

        bufs = []
        for k in range(rb.count):
            b = Buffer(index=k, type=VIDEO_CAPTURE, memory=MEM_MMAP)
            ioctl(fd, REQ_QUERYBUF, b)
            m = mmap.mmap(fd, b.length, mmap.MAP_SHARED,
                          mmap.PROT_READ | mmap.PROT_WRITE, offset=b.m_offset)
            bufs.append(m)
            ioctl(fd, REQ_QBUF, b)

        ioctl(fd, REQ_STREAMON, ctypes.c_uint32(VIDEO_CAPTURE))
        got = 0
        first = None
        t0 = time.time()
        while got < 5 and time.time() - t0 < 8.0:
            r, _, _ = select.select([fd], [], [], 2.0)
            if not r:
                break
            b = Buffer(type=VIDEO_CAPTURE, memory=MEM_MMAP)
            ioctl(fd, REQ_DQBUF, b)
            got += 1
            if first is None:
                first = bytes(bufs[b.index][:b.bytesused])
            ioctl(fd, REQ_QBUF, b)
        dt = time.time() - t0
        ioctl(fd, REQ_STREAMOFF, ctypes.c_uint32(VIDEO_CAPTURE))

        for m in bufs:
            m.close()
        rb.count = 0
        ioctl(fd, REQ_REQBUFS, rb)

        if first:
            with open('/tmp/cam_frame.yuyv', 'wb') as out:
                out.write(first)
        if got:
            fps = got / dt if dt > 0 else 0
            print('GRAB %d 帧，首帧 %d 字节，约 %.1f fps，已存 /tmp/cam_frame.yuyv'
                  % (got, len(first or b''), fps))
            print('RESULT PASS' if len(first or b'') > 100000 else 'RESULT FAIL 帧太小')
            return 0
        print('RESULT FAIL 没取到帧（优先查 Hub 供电）')
        return 1
    finally:
        os.close(fd)


if __name__ == '__main__':
    sys.exit(main())
