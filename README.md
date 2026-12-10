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

48 kHz microphone audio is averaged down to 2 kHz. An eight second window is kept, and once a
second a 16384 point FFT finds the strong tone at twice the line frequency. The exact frequency
comes from fitting a parabola to the peak. The search is a tight window around nominal with a
lock gate, so it never chases startup transients or stray tones.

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
