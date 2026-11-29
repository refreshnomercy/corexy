"""Inspect the connected K230 UART1 wires without driving either signal."""

import time

from machine import FPIOA, Pin


SIGNALS = ((9, FPIOA.GPIO9), (10, FPIOA.GPIO10))
SAMPLE_MS = 3000


def sample(fpioa, pins, pull_up):
    pull_down = 1 - pull_up
    for number, function in SIGNALS:
        fpioa.set_function(number, function, ie=1, oe=0, pu=pull_up,
                           pd=pull_down, st=1)
        fpioa.help(number)
    time.sleep_ms(20)

    highs = [0, 0]
    samples = 0
    started = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), started) < SAMPLE_MS:
        highs[0] += pins[0].value()
        highs[1] += pins[1].value()
        samples += 1

    for (number, _), high in zip(SIGNALS, highs):
        print("WIRE IO%d pull=%s high=%d low=%d" %
              (number, "up" if pull_up else "down", high, samples - high))


def main():
    fpioa = FPIOA()
    for number, function in SIGNALS:
        fpioa.set_function(number, function, ie=1, oe=0)
    pins = [Pin(number, Pin.IN) for number, _ in SIGNALS]
    print("WIRE PROBE: IO9/IO10 inputs only")
    sample(fpioa, pins, 0)
    sample(fpioa, pins, 1)
    print("WIRE PROBE DONE")


if __name__ == "__main__":
    main()
