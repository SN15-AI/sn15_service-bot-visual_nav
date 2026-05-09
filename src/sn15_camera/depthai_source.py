from __future__ import annotations

import json
from time import monotonic, sleep
from typing import Iterator

from .streams import CameraFrame, CameraSource, FeatureTrackSample, ImuSample, time_ns


class DepthAICapabilities:
    def __init__(
        self,
        sockets: tuple[str, ...],
        has_imu: bool,
        mxid: str,
        booted_usb_speed: str,
        cameras: tuple[dict[str, object], ...],
        imu_name: str,
        calibration_json: str | None,
    ) -> None:
        self.sockets = sockets
        self.has_imu = has_imu
        self.mxid = mxid
        self.booted_usb_speed = booted_usb_speed
        self.cameras = cameras
        self.imu_name = imu_name
        self.calibration_json = calibration_json

    @property
    def has_stereo(self) -> bool:
        return "CAM_B" in self.sockets and "CAM_C" in self.sockets

    def as_dict(self) -> dict[str, object]:
        return {
            "sockets": list(self.sockets),
            "has_imu": self.has_imu,
            "has_stereo": self.has_stereo,
            "mxid": self.mxid,
            "booted_usb_speed": self.booted_usb_speed,
            "cameras": list(self.cameras),
            "imu_name": self.imu_name,
            "calibration_available": self.calibration_json is not None,
        }


class DepthAICameraSource(CameraSource):
    """OAK-D source backed by DepthAI.

    The import is deliberately delayed so the package remains usable for tests
    and offline tools on machines without DepthAI installed.
    """

    def __init__(self, fps: float = 15.0, usb_speed: str = "high") -> None:
        self.fps = fps
        self.usb_speed = usb_speed
        self._capabilities: DepthAICapabilities | None = None

    def required_streams(self) -> tuple[str, ...]:
        capabilities = self._detect_capabilities()
        streams = ["rgb"]
        if capabilities.has_stereo:
            streams += ["left", "right", "depth"]
            streams += ["features_left", "features_right"]
        if capabilities.has_imu:
            streams.append("imu")
        return tuple(streams)

    def capabilities(self) -> dict[str, object]:
        return self._detect_capabilities().as_dict()

    def calibration_json(self) -> str | None:
        return self._detect_capabilities().calibration_json

    def frames(self, duration_s: float | None = None) -> Iterator[CameraFrame | ImuSample | FeatureTrackSample]:
        try:
            import depthai as dai
        except ImportError as exc:
            raise RuntimeError("DepthAI is not installed in the active virtual environment") from exc

        capabilities = self._detect_capabilities()
        pipeline = self._build_pipeline(dai, capabilities)
        kwargs = {}
        if self.usb_speed != "auto":
            kwargs["maxUsbSpeed"] = _usb_speed(dai, self.usb_speed)
        with dai.Device(pipeline, **kwargs) as device:
            queues = {stream: device.getOutputQueue(stream, maxSize=4, blocking=False) for stream in self.required_streams()}
            start = monotonic()
            fallback_sequence = 0
            while duration_s is None or monotonic() - start < duration_s:
                for stream, queue in queues.items():
                    packets = queue.tryGetAll()
                    for packet in packets:
                        if stream == "imu":
                            yield from self._imu_samples(packet, fallback_sequence)
                        elif stream.startswith("features_"):
                            yield self._features_from_packet(stream, packet, fallback_sequence)
                        else:
                            yield self._frame_from_packet(stream, packet, fallback_sequence)
                        fallback_sequence += 1
                sleep(0.001)

    def _detect_capabilities(self) -> DepthAICapabilities:
        if self._capabilities is not None:
            return self._capabilities
        try:
            import depthai as dai
        except ImportError as exc:
            raise RuntimeError("DepthAI is not installed in the active virtual environment") from exc

        args = [dai.OpenVINO.VERSION_UNIVERSAL]
        if self.usb_speed != "auto":
            args.append(_usb_speed(dai, self.usb_speed))
        with dai.Device(*args) as device:
            sockets = tuple(str(socket).split(".")[-1] for socket in device.getConnectedCameras())
            imu_name = str(device.getConnectedIMU()).strip()
            cameras = tuple(_camera_feature_to_dict(feature) for feature in device.getConnectedCameraFeatures())
            mxid = device.getMxId()
            booted_usb_speed = str(device.getUsbSpeed())
            try:
                calibration_json = _to_json_text(device.readCalibration().eepromToJson())
            except RuntimeError:
                calibration_json = None
        self._capabilities = DepthAICapabilities(
            sockets=sockets,
            has_imu=bool(imu_name),
            mxid=mxid,
            booted_usb_speed=booted_usb_speed,
            cameras=cameras,
            imu_name=imu_name,
            calibration_json=calibration_json,
        )
        return self._capabilities

    def _build_pipeline(self, dai, capabilities: DepthAICapabilities):
        pipeline = dai.Pipeline()

        cam_rgb = pipeline.create(dai.node.ColorCamera)
        cam_rgb.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        cam_rgb.setPreviewSize(640, 400)
        cam_rgb.setResolution(_color_resolution(dai))
        cam_rgb.setInterleaved(False)
        cam_rgb.setFps(self.fps)

        self._xout(pipeline, cam_rgb.preview, "rgb")

        if capabilities.has_stereo:
            mono_left = pipeline.create(dai.node.MonoCamera)
            mono_right = pipeline.create(dai.node.MonoCamera)
            mono_left.setBoardSocket(dai.CameraBoardSocket.CAM_B)
            mono_right.setBoardSocket(dai.CameraBoardSocket.CAM_C)
            mono_left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            mono_right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_400_P)
            mono_left.setFps(self.fps)
            mono_right.setFps(self.fps)

            stereo = pipeline.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.DEFAULT)
            stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
            stereo.setLeftRightCheck(True)
            stereo.setExtendedDisparity(True)
            stereo.setSubpixel(False)
            mono_left.out.link(stereo.left)
            mono_right.out.link(stereo.right)

            self._xout(pipeline, mono_left.out, "left")
            self._xout(pipeline, mono_right.out, "right")
            self._xout(pipeline, stereo.depth, "depth")
            self._feature_tracker_xout(pipeline, mono_left.out, "features_left")
            self._feature_tracker_xout(pipeline, mono_right.out, "features_right")

        if capabilities.has_imu:
            imu = pipeline.create(dai.node.IMU)
            imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 200)
            imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_RAW, 200)
            imu.setBatchReportThreshold(1)
            imu.setMaxBatchReports(10)
            self._xout(pipeline, imu.out, "imu")
        return pipeline

    @staticmethod
    def _xout(pipeline, output, name: str) -> None:
        import depthai as dai

        xout = pipeline.create(dai.node.XLinkOut)
        xout.setStreamName(name)
        output.link(xout.input)

    @staticmethod
    def _feature_tracker_xout(pipeline, output, name: str) -> None:
        import depthai as dai

        tracker = pipeline.create(dai.node.FeatureTracker)
        tracker.setHardwareResources(2, 2)
        try:
            config = tracker.initialConfig.get()
            config.motionEstimator.type = dai.FeatureTrackerConfig.MotionEstimator.Type.HW_MOTION_ESTIMATION
            tracker.initialConfig.set(config)
        except Exception:
            pass
        xout = pipeline.create(dai.node.XLinkOut)
        xout.setStreamName(name)
        output.link(tracker.inputImage)
        tracker.outputFeatures.link(xout.input)

    @staticmethod
    def _frame_from_packet(stream: str, packet, sequence: int) -> CameraFrame:
        frame = packet.getFrame()
        if stream == "rgb" and len(frame.shape) == 3 and frame.shape[0] == 3:
            frame = frame.transpose(1, 2, 0)
        height, width = frame.shape[:2]
        if hasattr(packet, "getSequenceNum"):
            sequence = int(packet.getSequenceNum())
        encoding = "depth_u16_le" if stream == "depth" else "mono8"
        if stream == "rgb":
            encoding = "rgb8"
        valid_ratio = None
        if stream == "depth":
            valid_ratio = float((frame > 0).sum()) / float(frame.size)
        return CameraFrame(
            stream=stream,
            timestamp_ns=time_ns(),
            width=int(width),
            height=int(height),
            encoding=encoding,
            payload=frame.tobytes(),
            depth_valid_ratio=valid_ratio,
            sequence=sequence,
        )

    @staticmethod
    def _imu_samples(packet, sequence: int) -> Iterator[ImuSample]:
        for imu_packet in packet.packets:
            accel = imu_packet.acceleroMeter
            gyro = imu_packet.gyroscope
            yield ImuSample(
                timestamp_ns=time_ns(),
                accel_mps2=(float(accel.x), float(accel.y), float(accel.z)),
                gyro_radps=(float(gyro.x), float(gyro.y), float(gyro.z)),
                sequence=sequence,
            )

    @staticmethod
    def _features_from_packet(stream: str, packet, sequence: int) -> FeatureTrackSample:
        if hasattr(packet, "getSequenceNum"):
            sequence = int(packet.getSequenceNum())
        features: list[dict[str, object]] = []
        for feature in getattr(packet, "trackedFeatures", []):
            position = getattr(feature, "position", None)
            features.append(
                {
                    "id": int(getattr(feature, "id", -1)),
                    "x": float(getattr(position, "x", 0.0)),
                    "y": float(getattr(position, "y", 0.0)),
                    "age": int(getattr(feature, "age", 0)),
                    "harris_score": float(getattr(feature, "harrisScore", 0.0)),
                    "tracking_status": str(getattr(feature, "trackingStatus", "")),
                }
            )
        return FeatureTrackSample(stream=stream, timestamp_ns=time_ns(), features=tuple(features), sequence=sequence)


def _color_resolution(dai):
    sensor_resolution = dai.ColorCameraProperties.SensorResolution
    return sensor_resolution.THE_1080_P


def _usb_speed(dai, speed: str):
    if speed == "high":
        return dai.UsbSpeed.HIGH
    if speed == "super":
        return dai.UsbSpeed.SUPER
    if speed == "super_plus":
        return dai.UsbSpeed.SUPER_PLUS
    raise ValueError(f"unsupported USB speed: {speed}")


def _camera_feature_to_dict(feature) -> dict[str, object]:
    return {
        "socket": str(feature.socket).split(".")[-1],
        "sensor_name": str(feature.sensorName),
        "width": int(feature.width),
        "height": int(feature.height),
        "name": str(feature.name),
        "supported_types": [str(sensor_type).split(".")[-1] for sensor_type in feature.supportedTypes],
        "has_autofocus": bool(feature.hasAutofocus),
    }


def _to_json_text(value) -> str:
    if isinstance(value, str):
        return value
    return json.dumps(value, indent=2, sort_keys=True)
