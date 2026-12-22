# SPI0 DMA on Raspberry Pi 4B

How SPI DMA works on the Pi 4B, how to enable the SPI controller so DMA is available, and how to verify it. Written against Raspberry Pi OS Bookworm on the Kuavo controller Pi (hostname `Kuavo`), December 2026.

## 1. What you can and cannot configure

- There is **no DMA toggle** in `raspi-config` or `config.txt`. DMA for SPI0 comes from the `dmas` / `dma-names` properties that the base device tree already gives the `fe204000.spi` node. The `spi-bcm2835` controller driver requests those two channels when it probes and holds them for as long as it is loaded.
- The only user-facing switch is the SPI controller itself: `dtparam=spi=on`. Without it the `spi_bcm2835` module is never loaded, so there is no controller, no `spi0.x` device and nothing for DMA to attach to.
- The CAN driver (`mcp251xfd`, `mcp2515`) and `spidev` never decide about DMA. They build `spi_message`s with DMA-safe buffers; the controller driver picks the mechanism **per transfer**.

### Per-transfer mechanism chosen by `spi-bcm2835`

| Transfer | Mechanism | Driver constant |
| :-- | :-- | :-- |
| Wire time under 30 µs | Polling in the caller's context | `BCM2835_SPI_POLLING_LIMIT_US = 30` |
| 30 µs or more, under 96 bytes | Interrupt-driven FIFO | |
| 96 bytes or more, buffer DMA-capable | DMA | `BCM2835_SPI_DMA_MIN_LENGTH = 96` |

Both constants are compile-time values in `drivers/spi/spi-bcm2835.c`, not device-tree or module parameters. Short transfers are polled on purpose: DMA setup costs more than a 20-byte transfer.

Consequence for the CAN driver: 22-byte TX object writes are polled, RX and TEF bulk reads cross 96 bytes once about five frames are pending and then use DMA. `ethtool -C can0 rx-usecs-irq 100` makes those reads larger, which is the real lever.

Pi 5 note: its SPI controllers live in the RP1 chip under a different driver with different thresholds. Everything here applies to the Pi 4B and earlier.

## 2. Enable the SPI controller

Either:

```bash
sudo raspi-config nonint do_spi 0
```

or add to `/boot/firmware/config.txt`:

```
dtparam=spi=on
```

Then add the overlay for what sits on SPI0:

| Hardware on SPI0 | Overlay line |
| :-- | :-- |
| Nothing yet, plain `/dev/spidev0.x` | default with `dtparam=spi=on`; `dtoverlay=spi0-1cs` for a single CS |
| MCP2518FD / MCP2517FD board, 40 MHz crystal, INT on GPIO25 | `dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25` |
| MCP2515 module, 8 MHz crystal, INT on GPIO25 | `dtoverlay=mcp2515-can0,oscillator=8000000,interrupt=25` |

Reboot after editing.

## 3. Verify, in order

```bash
lsmod | grep -E "spi_bcm2835|mcp251"
```
Expected: `spi_bcm2835` listed. `mcp251xfd` or `mcp251x` appears only with a CAN overlay.

```bash
ls /sys/bus/platform/drivers/spi-bcm2835/ /sys/bus/spi/devices/
```
Expected: `fe204000.spi` in the driver directory; `spi0.0` (and `spi0.1` with two chip selects) in the devices directory.

```bash
sudo mount -t debugfs none /sys/kernel/debug 2>/dev/null; sudo cat /sys/kernel/debug/dmaengine/summary
```
Expected, as recorded on the Kuavo Pi on 2026-12-21:

```
dma0 (fe007000.dma-controller): number of channels: 8
 dma0chan0    | fe300000.mmcnr:rx-tx
 dma0chan1    | fe204000.spi:tx
 dma0chan2    | fe204000.spi:rx
```

The summary lists only channels a driver currently holds. If the two `fe204000.spi` lines are missing:

- No `fe204000.spi` in the driver directory → SPI is still disabled; recheck `config.txt` and reboot.
- Controller present but no DMA client → look for the one message the driver prints in that case:

```bash
dmesg | grep -iE "spi|dma mode"
```
"not using dma mode" means an overlay or custom device tree removed the `dmas` property.

Note: `dmesg | grep spi0` shows nothing on a *successful* probe. Silence is not evidence either way; use the sysfs and debugfs checks above.

## 4. Exercise DMA with a spidev loopback

Jumper MOSI (header pin 19) to MISO (pin 21). A 256-byte transfer is above the 96-byte threshold, so it goes through DMA. Standard library only:

```python
import fcntl, struct, array, os
fd = os.open("/dev/spidev0.0", os.O_RDWR)
fcntl.ioctl(fd, 0x40046B04, struct.pack("I", 8_000_000))   # SPI_IOC_WR_MAX_SPEED_HZ
tx = array.array("B", range(256))
rx = array.array("B", [0] * 256)
tb, _ = tx.buffer_info(); rb, _ = rx.buffer_info()
msg = struct.pack("QQIIHBBI", tb, rb, 256, 8_000_000, 0, 8, 0, 0)
fcntl.ioctl(fd, 0x40206B00, msg)                            # SPI_IOC_MESSAGE(1)
print("loopback OK" if tx == rx else "MISMATCH")
```

DMA interrupt counts should rise by one or two per transfer:

```bash
grep -i dma /proc/interrupts
```

All-zero or all-one `rx` means the jumper is missing, not a DMA fault. For per-transfer detail:

```bash
sudo trace-cmd record -e spi:spi_transfer_start -e spi:spi_transfer_stop sleep 2 && trace-cmd report | head
```

## 5. SocketCAN loopback once the controller board is attached

With the CAN overlay loaded, `spi0.0` becomes `can0`. Controller-internal loopback needs no bus and no transceiver:

```bash
sudo apt install -y can-utils
sudo ip link set can0 type can bitrate 1000000 loopback on
sudo ip link set can0 up
candump can0 &
cansend can0 123#DEADBEEF
ip -s -details link show can0
```

For CAN FD on the MCP2518FD add `fd on dbitrate 5000000` to the link command and send with `cansend can0 123##1DEADBEEF`.

## 6. Interrupts: what a transfer costs

### 6.1 One DMA transfer, e.g. 130 bytes

One hardware interrupt, from one DMA channel, at completion.

- The SPI block's own interrupt is disabled in DMA mode (DMAEN + TA set, INTR/INTD not set).
- TX and RX DMA each have an IRQ line, but `spi-bcm2835` arms the completion interrupt on one descriptor only: RX for any transfer with a receive buffer, TX for transmit-only transfers (RX then drains into a scratch buffer without interrupt). The callback terminates the other channel and calls `spi_finalize_current_transfer`, which wakes the SPI message-pump kthread (a context switch, not an interrupt).
- 130 bytes is a single control block per channel, so no intermediate interrupts.
- Up to three leading bytes of an unaligned buffer are pushed through the FIFO by polling, no interrupt.

For comparison, the same 130 bytes in interrupt mode (no DMA) would raise about three interrupts: RXR when 48 of the 64 FIFO bytes are received, plus DONE. Under 30 µs of wire time the driver polls and raises none. That is why the DMA threshold sits at 96 bytes.

### 6.2 mcp251xfd without DMA, per CAN frame

The driver does **not** chunk SPI data into 13-byte pieces; 13 bytes is the Kuavo UDP-over-CAN packing, not anything on SPI. The SPI unit is one chip object per CAN frame, command and address included:

| SPI transfer | Bytes | Wire time at 16.7 MHz | Mechanism |
| :-- | :-- | :-- | :-- |
| TX object load | 18 | 9 µs | polled |
| FIFOCON write (TXREQ + UINC) | 3–4 | 2 µs | polled |
| RX object read (with timestamp) | 22 | 11 µs | polled |
| TEF entry read | 14 | 7 µs | polled |
| Bulk read of 3–5 objects | 62–110 | 30–53 µs | interrupt mode below 96 bytes, DMA above |

Per CAN frame, at 16.7 MHz SPI:

| Event | SPI interrupts | GPIO interrupt (chip INT pin) |
| :-- | :-- | :-- |
| Transmit: object load + FIFOCON write | 0 | 0 at send time |
| Transmit complete: TEF entry | 0 | 1 |
| Receive one frame | 0 | 1 |

SPI interrupts are zero because every per-frame transfer is under 30 µs and is polled. The cost is the chip's INT line: one hard GPIO interrupt per CAN event, each waking the driver's threaded handler for a 60–80 µs round of polled reads. The handler loops until the chip's INT register is clear, so events arriving during a round are absorbed.

Per 10-command / 10-feedback tick:

| Setup | GPIO interrupts | SPI interrupts |
| :-- | :-- | :-- |
| Classic CAN 1 Mbps, no coalescing | 15–20 (events 125 µs apart, little absorption) | 0 |
| CAN FD 5 Mbps, no coalescing | 8–12 (events 50 µs apart, rounds absorb neighbours) | 0–2 |
| Either, with coalescing (6.3) | 2–4 | 2–4 without DMA; 2–4 DMA completions with DMA |

Coalescing is an order-of-magnitude lever. DMA only changes the mechanism of the few large reads that coalescing creates.

### 6.3 Interrupt coalescing

Coalescing lets several events accumulate and handles them with one interrupt. Borrowed from Ethernet drivers ("interrupt moderation"); `ethtool -C` is the knob.

- **Without:** the MCP2518FD asserts INT as soon as one frame lands in the RX FIFO. One interrupt, one handler round, one object read, repeat 50 µs later.
- **With:** the driver holds INT until either threshold is reached, whichever comes first:
  - a count, `rx-frames-irq`: the FIFO reached N objects (chip half-full flag);
  - a time, `rx-usecs-irq`: a deadline since the first frame, enforced by an hrtimer in the driver that re-enables the interrupt.
  Then one interrupt, one bulk SPI read of all pending objects, large enough for DMA.
- Same on the transmit side for the TEF: `tx-frames-irq`, `tx-usecs-irq`.

**Trade-off: latency.** A coalesced frame waits up to `rx-usecs-irq`. At 500 Hz the last feedback lands about 1 ms into the tick; a 100 µs window moves it to 1.1 ms, which the budget absorbs. A 1 ms window would not.

**Setting it** (the interface must exist; see 6.4). The frame-count thresholds must equal half the ring size on this driver, so size the rings first:

```bash
sudo ip link set can0 down && sudo ethtool -G can0 rx 32 tx 16
sudo ethtool -C can0 rx-frames-irq 16 rx-usecs-irq 100 tx-frames-irq 8 tx-usecs-irq 100
sudo ip link set can0 up && ethtool -c can0
```

With ten frames per tick the count threshold of 16 is never reached, so the 100 µs timer is what fires.

### 6.4 "Cannot find device can0"

Seen on the Kuavo Pi on 2026-12-21 after SPI0 was enabled: `can0` only exists once a CAN controller is on SPI0 and its overlay is loaded. Until then `spi0.0` / `spi0.1` are plain `spidev` nodes:

```bash
cat /sys/bus/spi/devices/spi0.0/modalias   # spi:spidev today, spi:mcp2518fd after the overlay
```

After wiring the MCP2518FD board and adding `dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25`, reboot and check:

```bash
dmesg | grep -i mcp251 && ip -details link show can0
```

A healthy probe logs the chip revision and SPI clock; the link shows `can0` in state `STOPPED`. Usual probe failures, in order: wrong `oscillator` for the crystal on the board, INT on a different GPIO than the overlay names, board wired to SPI1 or CE1 while the overlay says `spi0-0`.

## 7. Side finding from the same boot log

The Kuavo Pi kernel reported `nohz_full=1` and `rcu_nocbs=1` as unknown parameters, so it was built without `CONFIG_NO_HZ_FULL` and `CONFIG_RCU_NOCB_CPU`. Only `isolcpus=1` and `irqaffinity=0,2,3` are in effect. Check the rest with:

```bash
sudo modprobe configs; zcat /proc/config.gz | grep -E "CONFIG_(PREEMPT_RT|NO_HZ_FULL|RCU_NOCB_CPU|HIGH_RES_TIMERS)="
```

If `PREEMPT_RT` is also unset, install `linux-image-rpi-v8-rt` or build with those options; the 500 Hz timing budget in the commissioning notes assumes the RT kernel.

## CAN FD object sizes on the motor bus (added 2026-12-22)

Since change `one-tick-leg-control-canfd` the motor channel `can0` runs CAN FD
(`fd on`, 5 Mbit/s data phase). In FD mode the mcp251xfd driver sizes every
RX and TEF object for a 64-byte payload: about 76 bytes per receive object
instead of 22, so the chip's 2 KiB object RAM holds about 26 objects in all.
The classic ring sizes noted above (`ethtool -G can0 rx 32 tx 16`) do not fit;
leave the driver's FD defaults until TD-004 item 2 has measured the last-reply
latency on the HAT, then size the rings from that measurement. `can1` (IMU)
stays classic and keeps the figures above.
