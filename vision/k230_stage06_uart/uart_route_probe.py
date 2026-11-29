"""Listen on both Yahboom K230 UART routes without driving their wires."""

import time

from machine import FPIOA, UART


ROUTES = (
    (1, UART.UART1, 9, FPIOA.UART1_TXD, 10, FPIOA.UART1_RXD),
    (2, UART.UART2, 11, FPIOA.UART2_TXD, 12, FPIOA.UART2_RXD),
)


def main():
    fpioa = FPIOA()
    ports = []
    totals = [0, 0]
    try:
        for label, channel, tx, tx_function, rx, rx_function in ROUTES:
            # CanMV requires the TX function to exist even for receive-only use.
            fpioa.set_function(tx, tx_function, ie=0, oe=0, pu=0, pd=0)
            fpioa.set_function(rx, rx_function, ie=1, oe=0, pu=1, pd=0)
            port = UART(channel, baudrate=115200, bits=UART.EIGHTBITS,
                        parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE,
                        timeout=5)
            ports.append((label, port))
            print("ROUTE UART%d IO%d RX only" % (label, rx))
        started = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), started) < 12000:
            for index, (label, port) in enumerate(ports):
                data = port.read(64)
                if data:
                    totals[index] += len(data)
                    print("ROUTE UART%d RX %r" % (label, data))
            time.sleep_ms(5)
    finally:
        for _, port in ports:
            port.deinit()
    print("ROUTE END UART1=%d UART2=%d bytes" % tuple(totals))


if __name__ == "__main__":
    main()
