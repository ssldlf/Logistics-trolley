#!/usr/bin/env python3
"""On-robot: software reset RealSense without unplug. Copy to /tmp or run in place."""
import glob, os, fcntl, time, subprocess, sys

USBDEVFS_RESET = 21780

def sh(cmd):
    p = subprocess.run(cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(p.stdout, end="")
    return p.returncode

def sudo(cmd):
    p = subprocess.run(
        "sudo -S bash -lc " + repr(cmd),
        shell=True,
        input=" \n",
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    print("SUDO:", cmd)
    print(p.stdout, end="")
    return p.returncode

sh("pkill -9 -f realsense || true")
sh("pkill -9 -f rs_camera || true")
sh("pkill -9 -f yolo_detect || true")
time.sleep(2)

dev = None
for d in glob.glob("/sys/bus/usb/devices/*"):
    try:
        v = open(d + "/idVendor").read().strip()
        p = open(d + "/idProduct").read().strip()
    except Exception:
        continue
    if v == "8086" and p == "0b3a":
        dev = d
        break
if not dev:
    print("NO_USB_SYSFS")
    sys.exit(2)

bus = open(dev + "/busnum").read().strip()
num = open(dev + "/devnum").read().strip()
node = f"/dev/bus/usb/{int(bus):03d}/{int(num):03d}"
print("node=", node)

sudo(f"echo 0 > {dev}/authorized")
time.sleep(2)
sudo(f"echo 1 > {dev}/authorized")
time.sleep(3)

# refresh
dev = None
for d in glob.glob("/sys/bus/usb/devices/*"):
    try:
        v = open(d + "/idVendor").read().strip()
        p = open(d + "/idProduct").read().strip()
    except Exception:
        continue
    if v == "8086" and p == "0b3a":
        bus = open(d + "/busnum").read().strip()
        num = open(d + "/devnum").read().strip()
        node = f"/dev/bus/usb/{int(bus):03d}/{int(num):03d}"
        break

try:
    fd = os.open(node, os.O_WRONLY)
    try:
        fcntl.ioctl(fd, USBDEVFS_RESET, 0)
        print("USBDEVFS_RESET OK")
    finally:
        os.close(fd)
except Exception as e:
    print("reset fail:", e)
    code = (
        "import os,fcntl\n"
        "fd=os.open(%r, os.O_WRONLY)\n"
        "fcntl.ioctl(fd, 21780, 0)\n"
        "os.close(fd)\n"
        "print('USBDEVFS_RESET OK sudo')\n"
    ) % node
    subprocess.run("sudo -S python3 -", shell=True, input=" \n" + code, text=True)

time.sleep(1)
sudo("modprobe -r uvcvideo || true")
time.sleep(1)
sudo("modprobe uvcvideo || true")
time.sleep(1)
sudo("command -v usbreset >/dev/null && usbreset 8086:0b3a || true")
time.sleep(2)

sh("rs-enumerate-devices -s 2>&1 | head -10")
sh("python3 -c \"import pyrealsense2 as rs; print('devs', len(list(rs.context().devices)))\"")
