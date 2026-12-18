# duatic_ecat_interface

A multibackend C++20 EtherCAT®¹ master library.

[![Humble](https://github.com/Duatic/duatic_ecat_interface/raw/badges/humble.svg)](https://github.com/Duatic/duatic_ecat_interface/actions/workflows/ci.yml)
[![Jazzy](https://github.com/Duatic/duatic_ecat_interface/raw/badges/jazzy.svg)](https://github.com/Duatic/duatic_ecat_interface/actions/workflows/ci.yml)
[![Kilted](https://github.com/Duatic/duatic_ecat_interface/raw/badges/kilted.svg)](https://github.com/Duatic/duatic_ecat_interface/actions/workflows/ci.yml)
[![Lyrical](https://github.com/Duatic/duatic_ecat_interface/raw/badges/lyrical.svg)](https://github.com/Duatic/duatic_ecat_interface/actions/workflows/ci.yml)
[![Rolling](https://github.com/Duatic/duatic_ecat_interface/raw/badges/rolling.svg)](https://github.com/Duatic/duatic_ecat_interface/actions/workflows/ci.yml)

This library supports different EtherCAT® master library backends depending on the users need.


# License

The contents are licensed under the BSD-3-Clause  [license](LICENSE).\
Images in this repository are to be licensed separately if you want to use them for any other usecase than forking this repository. Please open an issue in order to get in touch with us.
3D models may only be used for the sole purpose of operating a robotics stack. It is explicitly not allowed to use them for reproduction of any parts.

## EtherCAT® Master License

The EtherCAT Technology, and the trade name "EtherCAT" are the intellectual property of, and protected by Beckhoff Automation GmbH. You may review, edit, compile, link, debug the EtherCAT Master Code, provided that before implementing into a product, using, selling or otherwise distributing an EtherCAT Master License is obtained from Beckhoff Automation GmbH & Co.KG.

To receive a copy of the EtherCAT Master License contact Beckhoff Automation GmbH & Co.KG, Huelshorstweg 20, D-33415 Verl, Germany ([www.beckhoff.com](https://www.beckhoff.com)).

# Dependencies

All dependencies with their corresponding version are listed in the [repos.list](./repos.list).

| Name | Description | License
| ---  | --- | --- |
| [soem_vendor](https://github.com/Duatic/soem_vendor) | SOEM ROS vendor package | BSD-3-Clause, GPLv2 with Linktime exception |
| [duatic_message_logger](https://github.com/Duatic/duatic_message_logger) | Logging library which allows logging with and without ROS | BSD-3-Clause |
| [cxxopts](https://github.com/jarro2783/cxxopts) | Modern C++ CLI interface library | MIT |


# Tools

`bus_record` keeps a bus record: a YAML file per interface, by default `/srv/duatic/ecat/<interface>.yaml`, that lists the device at each position of the bus with its vendor id, product code and revision. A device that gives a serial also has its type, model and serial. The serial is a drive's identity: a drive is compared by its serial alone, any other device by vendor id and product code.

```bash
ros2 run duatic_ecat_interface bus_record write --bus ecat0
```

`write` scans the bus and writes the record. It refuses to replace a record without `--force`.

```bash
ros2 run duatic_ecat_interface bus_record validate --bus ecat0
```

`validate` compares the bus with the record and prints one line per difference. Values that changed without changing who is there, such as a name or a revision after a flash, are warnings and do not fail it.

```bash
ros2 run duatic_ecat_interface bus_record update --bus ecat0
```

`update` brings the record in line with the bus and says what changed. It refuses when fewer or more devices answer than the record lists, when a recorded serial is found at another position and the position that recorded it no longer gives it, and when a position recorded with a serial gives none now. Use `write --force` when the new set of devices is meant.

Use `update` when a drive was flashed or replaced in place. Use `write --force` when the order of the devices was changed on purpose. Both keep the record they replace as `<file>.previous`.

`validate` also takes `--label <bus>:<position>=<text>` to name a position in its output, and `--pass-when-in-use`.

| Exit code | Meaning |
| --- | --- |
| 0 | The bus equals the record, the record was written, or it needs no change. |
| 1 | For `write` and `validate`: the bus differs from the record, or no device answers. |
| 2 | The bus cannot be checked: no record, a record that cannot be read, no such interface, no rights, the bus in use, or wrong usage. Also an `update` that refuses, and a `write` over an existing record without `--force`. |

A record looks like this:

```yaml
format: 1
bus: ecat0
written: 2026-01-15T09:30:00Z
devices:
  - position: 1
    name: Example drive
    vendor_id: 0x0000abcd
    product_code: 0x00001234
    revision: 0x00000002
    drive:
      type: example_type
      model: EX-1
      serial: DD-0042
  - position: 2
    name: Example coupler
    vendor_id: 0x0000abcd
    product_code: 0x00005678
    revision: 0x00000001
```

Both tools open a raw socket, so they need root or `CAP_NET_RAW`. Neither runs on a bus that a master is using, because a scan is a second master. Without `--pass-when-in-use`, a bus in use is exit code 2. With `--pass-when-in-use`, `validate` says that it did not check and exits with 0.

`ecat_ports` asks every device on a bus for the state of its ports. Run it when a scan finds no device or when a cable is in doubt.

```bash
ros2 run duatic_ecat_interface ecat_ports ecat0
```

Positions are counted as in the record.

```text
ecat0: 2 devices answer, circulating bit clear
pos  type  port: link/loop(state)/comm, loop config
  1  0x11  p0:L/open/C,auto  p1:L/open/C,auto  p2:-/closed/-,auto  p3:-/closed/-,auto
  2  0x11  p0:L/open/C,auto  p1:-/closed/-,auto  p2:-/closed/-,auto  p3:-/closed/-,auto
```

# Contributing

Please see the [Contributing guide](./CONTRIBUTING.md)

---

¹ EtherCAT® is a registered trademark and patented technology, licensed by Beckhoff Automation GmbH, Germany.
