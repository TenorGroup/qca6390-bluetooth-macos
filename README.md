# QCA6390 Bluetooth for macOS

Native Bluetooth on macOS for the **Qualcomm QCA6390** (Killer AX500) when its Bluetooth half is wired to an
**Intel LPSS UART**, as on the Dell XPS 15 9500. Bluetooth shows up as the built-in adapter: menu bar, System
Settings and iCloud-synced pairings work as usual.

`bluetoothd` is not patched, BlueToolFixup is not needed, and it was developed with SIP on.

## Status

Tested on one machine: Dell XPS 15 9500 (i9-10885H, UART `8086:06a8`), macOS Tahoe 26.7.3 (25G342),
OpenCore, SMBIOS MacBookPro16,1.

| | |
|---|---|
| Mouse (Logitech MX Anywhere 3S) | Works, reconnects by itself |
| Headphones (Sony WH-1000XM5) | Works: music and microphone |
| AirPods | Works: music and microphone, pairing arrives through iCloud |
| Restart | Works |
| Hibernation (S4, `hibernatemode 25`) | Works since 0.2.1: two lid-close cycles on AC power, the mouse came back by itself. Longer sleeps and battery power not tested. 0.2.0 lost Bluetooth after waking, because the UART comes back in reset |
| S3 sleep | One test never woke up, and others report the same for this laptop. Use hibernation |
| Restart from macOS into Windows (dual boot) | Works since 0.2.2. Before that Windows came up without Bluetooth: the chip keeps our firmware and 3 Mbaud over a warm restart, and the Windows driver only looks for the boot ROM. The daemon now resets the chip when macOS shuts down, as Linux does. Checked once with a mouse |
| Restart from Windows into macOS | Works |
| Boot after full power loss | Not proven |
| AirDrop | Not supported. It needs AWDL in the Wi-Fi driver |
| Other machines, other macOS versions | Untested |

## Is this for you?

The chip's Bluetooth is not a USB device on this laptop, so it never appears in a USB list. In Linux, look for
`Bluetooth: hci0: setting up` followed by the chip name in `dmesg` (the `hci_uart` driver). The kext matches PCI ID `8086:06a8` only. On another Intel generation the
UART has a different ID and possibly a different clock: change `IOPCIMatch` in `kext/TenorBT.kext/Contents/Info.plist`
and check the 120 MHz base clock in `program()` in `kext/TenorBT.cpp`. **Be sure that ID is the Bluetooth UART**,
because the kext takes it over.

## How it works

```
bluetoothd <-> /dev/cu.BLTH | TenorBT.kext | /dev/tenorbt <-> tenorbtd <-> /dev/tenoruart | TenorBT.kext | UART <-> QCA6390
```

- **`TenorBT.kext`** drives the UART (3 Mbaud, RTS/CTS) and offers a null-modem pair of character devices, one end of
  which is the `/dev/cu.BLTH` that `bluetoothd` opens for built-in Bluetooth.
- **`tenorbtd`**, a root daemon, loads Qualcomm's firmware, relays HCI packets, and answers the Broadcom-only vendor
  commands that `bluetoothd` sends and this chip does not know.
- **Headset voice:** `bluetoothd` expects the chip to do mSBC coding. This chip passes voice through, so the daemon codes
  it, paced by the headset's own clock.

One trap worth knowing: a running chip sends `0xfd` and then says nothing until it hears `0xfc` (Qualcomm in-band sleep).
Dropping that byte while flushing old input makes the chip look dead.

## Install

Have a bootable backup of your EFI first. This is experimental kernel code.

1. Install the Xcode command line tools, then:

   ```bash
   ./firmware/fetch.sh
   ./build.sh
   ```

2. Copy `kext/TenorBT.kext` to `EFI/OC/Kexts` and add it to `Kernel -> Add` in `config.plist`
   (`ExecutablePath` `Contents/MacOS/TenorBT`, `PlistPath` `Contents/Info.plist`). Restart.
3. Install the daemon:

   ```bash
   sudo ./install-daemon.sh
   ```

To switch the kext off for one boot, add the boot argument `-tbtoff`. To remove the daemon, run
`sudo ./install-daemon.sh remove`, then take the kext out of the EFI.

## Troubleshooting

The log is `/var/log/tenorbt.log`; a healthy start ends with `ready, address ...` and `bluetoothd opened the port`.
`sudo pkill -USR1 tenorbtd` turns packet logging on and off. **That trace contains pairing keys: never post it**, and
delete the log afterwards. The normal log contains your adapter's Bluetooth address.

## Tests

`./tests/run.sh` runs the real daemon between a simulated chip and a simulated `bluetoothd`: firmware load, a headset call
in both directions, damaged voice frames and a stalled `bluetoothd`. It needs steps `fetch.sh` and `build.sh`, not the hardware.

## Licence and credits

MIT, see [LICENSE](LICENSE). The firmware is Qualcomm's (`LICENSE.qcom` in linux-firmware); it is downloaded, not included,
and is not covered by this licence. Protocol and register details were learned from Linux's `btqca`, `hci_qca` and
`intel-lpss` drivers. Written with Claude (Anthropic).
