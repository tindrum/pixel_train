# Pixel Train
My father-in-law has a Christmas yard standup decoration that consists of several train
cars and a train engine. The thing was festooned with incandescent Christmas lights
of various colors that illuminated the colored parts of the train, and had animated
wheels and smoke. Many of these lights were not lighting, so rather than chase down
which ones needed replacement, I removed the incandescents and glued in NeoPixel-compatible
LED bulbs in all the places there the incandescents had been. My brother had already 
written an Arduino program that made NeoPixels "dance" to the music using an ESP32
chip that can be programmed using Arduino programming tools and libraries.
I've got the wiring and power working, but now I need to program two channels of 
NeoPixels I've named 
#### The Color Channel
#### The Effects Channel

The system has a web interface. This is great for the end user, but the pages are hard-coded in the Arduino code, and not pretty code at that.
Some use of javascript lets many variables be changed visually and update immediately.

The web page triggers 

Now I need to update these parts:
#### Currently has one selectable effect from a list of several different ones. 
I need to make two selections, one for COLOR and one for EFFECTS,
to run two different strings of NeoPixel lights.

