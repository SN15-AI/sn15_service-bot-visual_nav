# CANalyst Motor Bridge Reliability

## Evidence

- ROS 2 launch is responsible for starting processes, monitoring process state, and reacting to process events. Its event and timer actions are suitable for sequencing hardware bringup before heavier nodes start.
- ROS 2 managed-node design recommends external supervision so components are only allowed to execute behavior after required transitions and prerequisites are satisfied.
- `canalystii.CanalystDevice(bitrate=500000)` initializes and starts both CANalyst channels; this matches the known-working Roast motor stack and the upstream canalystii standalone usage notes.
- The working Roast motor driver sends repeated motor frames as a single batched CANalyst send and sleeps 1 ms after each logical write.
- `python-can` is the maintained standard Python CAN abstraction used across CAN adapters. Its CANalyst-II backend still uses the `canalystii` USB driver, but exposes a normal `Bus` API with `send()`, `flush_tx_buffer()`, and `shutdown()`.
- The CANalyst-II backend timeout only covers adapter transmit backlog; it is not a full CAN arbitration watchdog. The bridge therefore avoids bursty queued writes and sends at a bounded command rate.

## Design Direction

- Start the safety gate before the drive bridge so `/sn15/safe_cmd_vel` publishes zero before CAN opens.
- Keep launch fail-closed: if the drive bridge exits, shutdown the whole launch.
- Prefer `python-can`'s CANalyst-II Bus interface. Keep the direct `canalystii` transport as an explicit fallback.
- Preserve the Roast-compatible CAN frame contents and 1 ms pacing.
- Use a bounded 1000 ms CAN send timeout; the earlier 100 ms runtime timeout was too aggressive for this adapter under ROS scheduling load.
- Buffer the latest ROS command and transmit to CAN from a fixed-rate command pump instead of writing every incoming Nav2 callback.
- Suppress duplicate zero velocity CAN writes. The safety gate publishes zeros frequently, but repeated identical zero commands do not need to hit USB after the first zero stop.
- Do not hide nonzero velocity send failures. A failed nonzero CAN command remains a drive fault, and the drive bridge exits so launch fails closed.

## Operational Rule

If CANalyst write timeouts occur repeatedly, reset or replug the CANalyst USB adapter before further movement tests. The adapter can remain visible in `lsusb` while its bulk endpoint is still not accepting writes.

## References

- `python-can` CANalyst-II interface documentation:
  https://python-can.readthedocs.io/en/stable/interfaces/canalystii.html
- Installed `python-can` CANalyst-II backend:
  `can.interfaces.canalystii.CANalystIIBus`
- CANopen/CiA 402 velocity mode objects:
  0x6040 controlword, 0x6060 mode, and 0x60FF target velocity.
