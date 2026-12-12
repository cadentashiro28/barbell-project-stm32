# UART Serial Terminal (Linux)

Debug output (`printf`) goes out over **USART1 @ 921600 baud, 8N1**.
The ST-Link virtual COM port usually shows up as `/dev/ttyACM0`.

## Find the device
```bash
ls /dev/ttyACM* /dev/ttyUSB*
```

## Open a terminal
```bash
# screen (exit: Ctrl+A, then K, then y)
screen /dev/ttyACM0 921600

# picocom (exit: Ctrl+A, then Ctrl+X)
picocom -b 921600 /dev/ttyACM0
```

## Permission denied?
Add yourself to the `dialout` group, then log out and back in:
```bash
sudo usermod -aG dialout $USER
```

## Seeing nothing?
- Check that USART1's TX/RX pins are routed to the ST-Link VCP pins. Many Nucleo boards wire the VCP to a different USART (e.g. LPUART1 / USART2).
- If not, use a USB-UART adapter instead (shows up as `/dev/ttyUSB0`).
