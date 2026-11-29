"""Temporary CanMV IDE test for the Yahboom K230 communication connector."""

import time

from machine import FPIOA, UART


# Link mode answers STM32 PING only. For a disconnected K230 with TXD and
# RXD jumpered on its communication connector, set this to True.
LOOPBACK = False
TX_PIN = 9
RX_PIN = 10
PONG = b"PONG 000000000 0 0\r\n"


def main():
    fpioa = FPIOA()
    fpioa.set_function(TX_PIN, FPIOA.UART1_TXD, ie=0, oe=1)
    fpioa.set_function(RX_PIN, FPIOA.UART1_RXD, ie=1, oe=0, pu=1)
    fpioa.help(TX_PIN)
    fpioa.help(RX_PIN)
    uart = UART(UART.UART1, baudrate=115200, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE, timeout=5)

    buffer = b""
    loop_count = 0
    echo_count = 0
    expected_echoes = set()
    received_bytes = 0
    ping_count = 0
    pong_count = 0
    started = next_loop = time.ticks_ms()
    duration = 4000 if LOOPBACK else 15000
    print("UART1 PROBE: %s, IO9 TX, IO10 RX, 115200 8N1" %
          ("local loopback" if LOOPBACK else "wait for STM32 PING"))
    try:
        while time.ticks_diff(time.ticks_ms(), started) < duration:
            now = time.ticks_ms()
            if LOOPBACK and loop_count < 3 and time.ticks_diff(now, next_loop) >= 0:
                loop_count += 1
                marker = ("K230 UART1 LOOP %d" % loop_count).encode("ascii")
                packet = marker + b"\r\n"
                written = uart.write(packet)
                print("UART1 TX:", repr(packet), "wrote", written, "of", len(packet))
                if written == len(packet):
                    expected_echoes.add(marker)
                next_loop = time.ticks_add(now, 1000)

            raw = uart.read(64)
            if raw:
                print("UART1 RAW RX:", repr(raw))
                received_bytes += len(raw)
                buffer = (buffer + raw)[-256:]
                while b"\n" in buffer:
                    line, buffer = buffer.split(b"\n", 1)
                    line = line.strip()
                    if LOOPBACK:
                        if line in expected_echoes:
                            expected_echoes.remove(line)
                            echo_count += 1
                    elif line == b"PING":
                        ping_count += 1
                        written = uart.write(PONG)
                        print("UART1 TX:", repr(PONG), "wrote", written, "of", len(PONG))
                        if written == len(PONG):
                            pong_count += 1
            time.sleep_ms(10)
    finally:
        uart.deinit()

    if LOOPBACK:
        print("LOOPBACK %d/%d matched, rx_bytes=%d" %
              (echo_count, loop_count, received_bytes))
    else:
        print("LINK PROBE rx_bytes=%d ping_lines=%d pong_writes=%d" %
              (received_bytes, ping_count, pong_count))


if __name__ == "__main__":
    main()
