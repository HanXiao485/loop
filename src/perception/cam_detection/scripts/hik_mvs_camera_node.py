#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys
import signal
from ctypes import byref, c_ubyte, cast, memset, POINTER, sizeof

import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image


def _ip_u32_to_str(ip_u32):
    return "{}.{}.{}.{}".format(
        (ip_u32 & 0xFF000000) >> 24,
        (ip_u32 & 0x00FF0000) >> 16,
        (ip_u32 & 0x0000FF00) >> 8,
        ip_u32 & 0x000000FF,
    )


class HikMvsCameraNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.cam = None
        self.grabbing = False

        self.ip = rospy.get_param("~ip", "192.168.144.9")
        self.frame_id = rospy.get_param("~frame_id", "camera_link")
        self.image_topic = rospy.get_param("~image_topic", "/cam_detection/image_raw")
        self.camera_info_topic = rospy.get_param("~camera_info_topic", "/cam_detection/camera_info")
        self.loop_rate_hz = rospy.get_param("~loop_rate_hz", 30.0)
        self.timeout_ms = rospy.get_param("~timeout_ms", 1000)
        self.payload_size = rospy.get_param("~payload_size", 0)
        self.exposure_time_us = float(rospy.get_param("~exposure_time_us", 0.0))
        self.exposure_auto = rospy.get_param("~exposure_auto", False)

        self.sdk_python_path = rospy.get_param(
            "~sdk_python_path", "/opt/MVS/Samples/aarch64/Python/MvImport"
        )

        self.pub_img = rospy.Publisher(self.image_topic, Image, queue_size=1)
        self.pub_info = rospy.Publisher(self.camera_info_topic, CameraInfo, queue_size=1)

        self._load_mvs_sdk()

        signal.signal(signal.SIGINT, self._sig_handler)
        signal.signal(signal.SIGTERM, self._sig_handler)

    def _load_mvs_sdk(self):
        if self.sdk_python_path and self.sdk_python_path not in sys.path:
            sys.path.append(self.sdk_python_path)

        try:
            from MvCameraControl_class import (  # pylint: disable=import-error
                MvCamera,
                MV_CC_DEVICE_INFO,
                MV_CC_DEVICE_INFO_LIST,
                MV_FRAME_OUT_INFO_EX,
            )
            import MvCameraControl_class as mv_mod  # pylint: disable=import-error
            import CameraParams_header as cam_hdr  # pylint: disable=import-error
            from PixelType_header import (  # pylint: disable=import-error
                PixelType_Gvsp_BGR8_Packed,
                PixelType_Gvsp_RGB8_Packed,
            )
        except Exception as exc:
            rospy.logfatal(
                "Import MVS SDK failed. sdk_python_path=%s err=%s",
                self.sdk_python_path,
                str(exc),
            )
            raise

        self.MvCamera = MvCamera
        self.MV_CC_DEVICE_INFO = MV_CC_DEVICE_INFO
        self.MV_CC_DEVICE_INFO_LIST = MV_CC_DEVICE_INFO_LIST
        self.MV_FRAME_OUT_INFO_EX = MV_FRAME_OUT_INFO_EX

        # Different MVS Python versions expose symbols with different names.
        self.MV_CC_INTVALUE = getattr(cam_hdr, "MVCC_INTVALUE", None)
        if self.MV_CC_INTVALUE is None:
            self.MV_CC_INTVALUE = getattr(mv_mod, "MVCC_INTVALUE", None)
        if self.MV_CC_INTVALUE is None:
            self.MV_CC_INTVALUE = getattr(mv_mod, "MV_CC_INTVALUE", None)

        self.MV_CC_FLOATVALUE = getattr(cam_hdr, "MVCC_FLOATVALUE", None)
        if self.MV_CC_FLOATVALUE is None:
            self.MV_CC_FLOATVALUE = getattr(mv_mod, "MVCC_FLOATVALUE", None)

        self.MV_CC_PIXEL_CONVERT_PARAM_EX = getattr(cam_hdr, "MV_CC_PIXEL_CONVERT_PARAM_EX", None)
        if self.MV_CC_PIXEL_CONVERT_PARAM_EX is None:
            self.MV_CC_PIXEL_CONVERT_PARAM_EX = getattr(mv_mod, "MV_CC_PIXEL_CONVERT_PARAM_EX", None)

        self.MV_GIGE_DEVICE = getattr(mv_mod, "MV_GIGE_DEVICE", None)
        self.MV_OK = getattr(mv_mod, "MV_OK", None)
        self.MV_TRIGGER_MODE_OFF = getattr(mv_mod, "MV_TRIGGER_MODE_OFF", None)

        if self.MV_CC_INTVALUE is None:
            raise RuntimeError("Cannot locate MVCC_INTVALUE/MV_CC_INTVALUE in MVS Python SDK")
        if self.MV_CC_FLOATVALUE is None:
            raise RuntimeError("Cannot locate MVCC_FLOATVALUE in MVS Python SDK")
        if self.MV_CC_PIXEL_CONVERT_PARAM_EX is None:
            raise RuntimeError("Cannot locate MV_CC_PIXEL_CONVERT_PARAM_EX in MVS Python SDK")
        if self.MV_GIGE_DEVICE is None or self.MV_OK is None or self.MV_TRIGGER_MODE_OFF is None:
            raise RuntimeError("Cannot locate required constants (MV_GIGE_DEVICE/MV_OK/MV_TRIGGER_MODE_OFF)")

        self.PixelType_Gvsp_RGB8_Packed = PixelType_Gvsp_RGB8_Packed
        self.PixelType_Gvsp_BGR8_Packed = PixelType_Gvsp_BGR8_Packed

    def _select_device_by_ip(self):
        dev_list = self.MV_CC_DEVICE_INFO_LIST()
        ret = self.MvCamera.MV_CC_EnumDevices(self.MV_GIGE_DEVICE, dev_list)
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_EnumDevices failed: 0x{:x}".format(ret))

        if dev_list.nDeviceNum <= 0:
            raise RuntimeError("No GigE camera found")

        for i in range(dev_list.nDeviceNum):
            dev_info = cast(dev_list.pDeviceInfo[i], POINTER(self.MV_CC_DEVICE_INFO)).contents
            ip = _ip_u32_to_str(dev_info.SpecialInfo.stGigEInfo.nCurrentIp)
            if ip == self.ip:
                rospy.loginfo("Matched camera index=%d ip=%s", i, ip)
                return dev_info

        raise RuntimeError("Cannot find camera with ip={}".format(self.ip))

    def _open(self):
        ret = self.MvCamera.MV_CC_Initialize()
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_Initialize failed: 0x{:x}".format(ret))

        dev_info = self._select_device_by_ip()
        self.cam = self.MvCamera()

        ret = self.cam.MV_CC_CreateHandle(dev_info)
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_CreateHandle failed: 0x{:x}".format(ret))

        ret = self.cam.MV_CC_OpenDevice()
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_OpenDevice failed: 0x{:x}".format(ret))

        packet_size = self.cam.MV_CC_GetOptimalPacketSize()
        if int(packet_size) > 0:
            ret = self.cam.MV_CC_SetIntValue("GevSCPSPacketSize", packet_size)
            if ret != self.MV_OK:
                rospy.logwarn("Set GevSCPSPacketSize failed: 0x%x", ret)

        ret = self.cam.MV_CC_SetEnumValue("TriggerMode", self.MV_TRIGGER_MODE_OFF)
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_SetEnumValue TriggerMode failed: 0x{:x}".format(ret))

        if self.exposure_time_us > 0.0:
            ret = self.cam.MV_CC_SetEnumValueByString(
                "ExposureAuto", "Continuous" if self.exposure_auto else "Off"
            )
            if ret != self.MV_OK:
                raise RuntimeError("Set ExposureAuto failed: 0x{:x}".format(ret))

            ret = self.cam.MV_CC_SetFloatValue("ExposureTime", self.exposure_time_us)
            if ret != self.MV_OK:
                raise RuntimeError("Set ExposureTime failed: 0x{:x}".format(ret))

            exposure = self.MV_CC_FLOATVALUE()
            memset(byref(exposure), 0, sizeof(exposure))
            ret = self.cam.MV_CC_GetFloatValue("ExposureTime", exposure)
            if ret != self.MV_OK:
                raise RuntimeError("Get ExposureTime failed: 0x{:x}".format(ret))
            rospy.loginfo(
                "ExposureTime set: requested=%.3f us, current=%.3f us, range=[%.3f, %.3f] us",
                self.exposure_time_us,
                exposure.fCurValue,
                exposure.fMin,
                exposure.fMax,
            )

        if self.payload_size <= 0:
            st_param = self.MV_CC_INTVALUE()
            memset(byref(st_param), 0, sizeof(st_param))
            ret = self.cam.MV_CC_GetIntValue("PayloadSize", st_param)
            if ret != self.MV_OK:
                raise RuntimeError("MV_CC_GetIntValue PayloadSize failed: 0x{:x}".format(ret))
            self.payload_size = int(st_param.nCurValue)

        ret = self.cam.MV_CC_StartGrabbing()
        if ret != self.MV_OK:
            raise RuntimeError("MV_CC_StartGrabbing failed: 0x{:x}".format(ret))

        self.grabbing = True
        rospy.loginfo("MVS camera open success, payload_size=%d", self.payload_size)

    def _close(self):
        if self.cam is None:
            self.MvCamera.MV_CC_Finalize()
            return

        if self.grabbing:
            self.cam.MV_CC_StopGrabbing()
            self.grabbing = False

        self.cam.MV_CC_CloseDevice()
        self.cam.MV_CC_DestroyHandle()
        self.cam = None
        self.MvCamera.MV_CC_Finalize()

    def _frame_to_bgr(self, data_buf, frame_info):
        w = int(frame_info.nWidth)
        h = int(frame_info.nHeight)
        pix = int(frame_info.enPixelType)
        frame_len = int(frame_info.nFrameLen)

        if pix == self.PixelType_Gvsp_RGB8_Packed:
            rgb = np.frombuffer(data_buf, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
            return rgb[:, :, ::-1]

        if pix == self.PixelType_Gvsp_BGR8_Packed:
            return np.frombuffer(data_buf, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))

        dst_len = w * h * 3
        dst_buf = (c_ubyte * dst_len)()

        cvt_param = self.MV_CC_PIXEL_CONVERT_PARAM_EX()
        memset(byref(cvt_param), 0, sizeof(cvt_param))
        cvt_param.nWidth = w
        cvt_param.nHeight = h
        cvt_param.pSrcData = data_buf
        cvt_param.nSrcDataLen = frame_len
        cvt_param.enSrcPixelType = pix
        cvt_param.enDstPixelType = self.PixelType_Gvsp_BGR8_Packed
        cvt_param.pDstBuffer = dst_buf
        cvt_param.nDstBufferSize = dst_len

        ret = self.cam.MV_CC_ConvertPixelTypeEx(cvt_param)
        if ret != self.MV_OK:
            rospy.logwarn_throttle(2.0, "Convert pixel type failed: 0x%x, src=%d", ret, pix)
            return None

        return np.frombuffer(dst_buf, dtype=np.uint8, count=dst_len).reshape((h, w, 3))

        return None

    def _publish(self, bgr, width, height):
        stamp = rospy.Time.now()

        img_msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id

        info_msg = CameraInfo()
        info_msg.header.stamp = stamp
        info_msg.header.frame_id = self.frame_id
        info_msg.width = int(width)
        info_msg.height = int(height)

        self.pub_img.publish(img_msg)
        self.pub_info.publish(info_msg)

    def _sig_handler(self, signum, _frame):
        rospy.loginfo("Signal %s received, closing camera...", signum)
        self._close()
        rospy.signal_shutdown("signal")

    def run(self):
        self._open()
        rate = rospy.Rate(self.loop_rate_hz)
        data_buf = (c_ubyte * self.payload_size)()
        frame_info = self.MV_FRAME_OUT_INFO_EX()

        while not rospy.is_shutdown():
            memset(byref(frame_info), 0, sizeof(frame_info))
            ret = self.cam.MV_CC_GetOneFrameTimeout(data_buf, self.payload_size, frame_info, self.timeout_ms)
            if ret != self.MV_OK:
                rospy.logwarn_throttle(2.0, "Get frame timeout/error: 0x%x", ret)
                rate.sleep()
                continue

            bgr = self._frame_to_bgr(data_buf, frame_info)
            if bgr is None:
                rospy.logwarn_throttle(
                    5.0,
                    "Unsupported pixel type=%d and SDK conversion failed, check camera PixelFormat",
                    int(frame_info.enPixelType),
                )
                rate.sleep()
                continue

            self._publish(bgr, frame_info.nWidth, frame_info.nHeight)
            rate.sleep()

        self._close()


if __name__ == "__main__":
    rospy.init_node("cam_detection")
    node = HikMvsCameraNode()
    node.run()
