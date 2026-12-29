# WS2812Cap

Simple capture card for WS2812 LEDs for a certain circular music game.

No warranty for anything so if you break anything while trying to put this together it's your fault.

## Hardware

* Pi Pico
* 3x 10k resistor
* JST SM2 Y-cable (1 pins to 2 sockets)
* JST SM2P plug (the side with the pins)

### Assembly

* Connect the Y-cable to the port that goes to the ring LEDs
* Connect one end of the Y-cable to the ring. Make sure your Y-cable does not reverse the polarity along the way, mine did. Reassemble the connector correctly if needed.
* Find which line on the remaining SM2P to the is ground. Connect that one to the ground of your Pi Pico.
* The other line goes through a 10k resistor and into pin GP1 (consult [main.c](main.c) for specific pin definition).
* The other two 10k resistors are placed in series between GP1 and ground. This effectively makes a 5V to 3V3 divider so that even if your Pico is not powered when the cab turns on it doesn't fry the GPIO immediately. (Hence why GP1, I learned it the hard way on GP0 first.)

### Usage

* Plug into the PC
* Run the [visualizer](./vibecoded_visualizer/) script
* Add an OBS Browser source pointed to the script's web frontend.
* Place it as you like.

