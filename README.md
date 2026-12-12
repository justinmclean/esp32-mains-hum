# Mains hum monitor

An M5Stack CoreS3 that listens to the mains hum and shows what the power grid is doing.

The microphone picks up the 50 Hz (or 60 Hz) hum from the mains, mostly as electrical
interference rather than sound, so it works in a quiet room and even on battery, as long as
it is near mains wiring. From that hum it shows:

- **Grid frequency**, live, measured to about a thousandth of a Hz.
- **Drift**, how the frequency moves against its own recent average, with a three minute graph.
  The grid runs a touch fast when there is spare power and a touch slow when it is strained.
- **Grid standard**, 50 Hz or 60 Hz, from whichever tone is loudest.
- **Harmonics**, the strength of the hum at each multiple of the line frequency, as a rough
  reading of how clean the supply looks.

## How it works

The microphone runs at 48 kHz. M5Unified's `M5.Mic.record()` only queues a buffer for the mic
task to fill later, so the app keeps two buffers queued and reads each one in the buffer
release callback, averaging it down to 2 kHz into an eight second history and queuing it
again straight away. That way no audio is lost or read half-written.

Once a second a 16384 point FFT finds the strong tone at twice the line frequency, and the
exact frequency comes from fitting a parabola to the peak. The search is a tight window around
nominal with a lock gate, so it never chases startup transients or stray tones.

The grid standard is chosen by a vote, not by one reading: a faint hum lets noise or a stray
tone near 120 Hz win now and then. 50 Hz (50 and 100 Hz) or 60 Hz (60 and 120 Hz) has to win
clearly five times to be chosen, and the other has to win 30 times in a row to replace it.
The screen says "Finding the hum" until then.

Every 30 readings the serial port (115200) prints the tone levels and the microphone's real
sample rate, measured against the chip's timer.

## Honesty notes

- The **drift** is reliable: the board's own clock error is a fixed bias that cancels out when
  you look at change, so the movement is real even if the absolute value is a hair off.
- The **absolute** frequency has a small fixed bias (a few mHz) from the board's crystal, which
  there is no grid reference on hand to remove. So the app shows deviation from its own ~10
  minute average, not an absolute "spare or strain" verdict.
- The **harmonics** are measured acoustically/electrically through the microphone front end, so
  the distortion figure is an indicator, not a calibrated power quality meter. It only shows a
  number when the signal is strong, and is best read as "is it changing" rather than "is it bad".
  A wire antenna on an analogue pin might give cleaner electrical harmonics, but that is an idea,
  not something this project has tried.

## Build and flash

    cd firmware
    pio run -t upload

`tools/screenshot.py <port> out.png` grabs the screen over USB (send the firmware an "s").
