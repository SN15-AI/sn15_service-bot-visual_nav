from unittest import TestCase

from sn15_drive.canalyst_transport import CanFrame, CanalystTransport, CanalystTransportConfig


class FakeCanalystDevice:
    def __init__(self, device_index: int = 0) -> None:
        self.device_index = device_index
        self.init_calls: list[tuple[int, int | None, bool]] = []
        self.send_calls: list[tuple[int, object, float | None]] = []
        self.stop_calls: list[int] = []
        self.receive_batches: list[list[object]] = []

    def init(self, channel: int, bitrate: int | None = None, timing0: int | None = None, timing1: int | None = None, start: bool = True) -> None:
        self.init_calls.append((channel, bitrate, start))

    def send(self, channel: int, messages: object, flush_timeout: float | None = None) -> bool:
        self.send_calls.append((channel, messages, flush_timeout))
        return True

    def receive(self, channel: int) -> list[object]:
        if self.receive_batches:
            return self.receive_batches.pop(0)
        return []

    def stop(self, channel: int) -> None:
        self.stop_calls.append(channel)


class FakeMessage:
    def __init__(self, **kwargs: object) -> None:
        self.kwargs = kwargs
        self.can_id = kwargs.get("can_id", 0)
        self.remote = kwargs.get("remote", False)
        self.extended = kwargs.get("extended", False)
        self.data_len = kwargs.get("data_len", 0)
        self.data = kwargs.get("data", (0,) * 8)


class CanalystTransportTests(TestCase):
    def test_open_initializes_configured_channel(self) -> None:
        devices: list[FakeCanalystDevice] = []

        def factory(device_index: int = 0) -> FakeCanalystDevice:
            device = FakeCanalystDevice(device_index=device_index)
            devices.append(device)
            return device

        transport = CanalystTransport(
            CanalystTransportConfig(device_index=1, channel=0, bitrate=500000),
            device_factory=factory,
            message_factory=FakeMessage,
        )

        transport.open()

        self.assertTrue(transport.opened)
        self.assertEqual(devices[0].device_index, 1)
        self.assertEqual(devices[0].init_calls, [(0, 500000, True)])

    def test_send_frame_pads_data_and_uses_flush_timeout(self) -> None:
        device = FakeCanalystDevice()
        transport = CanalystTransport(
            CanalystTransportConfig(channel=0, flush_timeout_s=0.25),
            device_factory=lambda device_index=0: device,
            message_factory=FakeMessage,
        )
        transport.open()

        result = transport.send_frame(CanFrame(can_id=0x601, data=b"\x01\x02\x03"))

        self.assertTrue(result)
        channel, messages, flush_timeout = device.send_calls[0]
        self.assertEqual(channel, 0)
        self.assertEqual(flush_timeout, 0.25)
        message = messages[0]
        self.assertEqual(message.kwargs["can_id"], 0x601)
        self.assertEqual(message.kwargs["data_len"], 3)
        self.assertEqual(message.kwargs["data"], (1, 2, 3, 0, 0, 0, 0, 0))

    def test_send_frame_omits_flush_timeout_when_none(self) -> None:
        device = FakeCanalystDevice()
        transport = CanalystTransport(
            CanalystTransportConfig(channel=0, flush_timeout_s=None),
            device_factory=lambda device_index=0: device,
            message_factory=FakeMessage,
        )
        transport.open()

        transport.send_frame(CanFrame(can_id=0x601, data=b"\x01"))

        self.assertIsNone(device.send_calls[0][2])

    def test_send_requires_open_transport(self) -> None:
        transport = CanalystTransport(device_factory=lambda device_index=0: FakeCanalystDevice(), message_factory=FakeMessage)

        with self.assertRaises(RuntimeError):
            transport.send_frame(CanFrame(can_id=0x601, data=b""))

    def test_close_stops_open_channel(self) -> None:
        device = FakeCanalystDevice()
        transport = CanalystTransport(
            CanalystTransportConfig(channel=1),
            device_factory=lambda device_index=0: device,
            message_factory=FakeMessage,
        )
        transport.open()

        transport.close()

        self.assertFalse(transport.opened)
        self.assertEqual(device.stop_calls, [1])

    def test_receive_frames_converts_device_messages(self) -> None:
        device = FakeCanalystDevice()
        device.receive_batches.append([FakeMessage(can_id=0x581, data=(1, 2, 3, 4, 0, 0, 0, 0), data_len=4)])
        transport = CanalystTransport(
            CanalystTransportConfig(channel=0),
            device_factory=lambda device_index=0: device,
            message_factory=FakeMessage,
        )
        transport.open()

        frames = transport.receive_frames()

        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].can_id, 0x581)
        self.assertEqual(frames[0].data, b"\x01\x02\x03\x04")

    def test_rejects_invalid_frames_before_usb_send(self) -> None:
        with self.assertRaises(ValueError):
            CanFrame(can_id=0x800, data=b"", extended=False)
        with self.assertRaises(ValueError):
            CanFrame(can_id=0x1FFFFFFF + 1, data=b"", extended=True)
        with self.assertRaises(ValueError):
            CanFrame(can_id=0x601, data=b"123456789")
