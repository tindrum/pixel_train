# Pixel Train
My father-in-law has a Christmas yard standup decoration that consists of several train
cars and a train engine. The thing was festooned with incandescent Christmas lights
of various colors that illuminated the colored parts of the train, and had animated
wheels and smoke. Many of these lights were not lighting, so rather than chase down
which ones needed replacement, I removed the incandescents and glued in NeoPixel-compatible
LED bulbs in all the places where the incandescents had been. My brother had already 
written an Arduino program that made NeoPixels "dance" to the music using an ESP32
chip that can be programmed using Arduino programming tools and libraries.

## System Overview
### Web Interface
A web interface is available to the user on the wifi network hard-coded into the program (MARK: WiFi config).
TODO: Make all web pages return to a webpage after modifying a variable.
Some pages merely return "OK" text, but not even a "back" button, so a web app link on 
an iPhone, for example, orphans the user on the "OK" page with no way back into the system.

### Javascript modifies variables
Some use of javascript lets many variables be changed visually and update immediately.

The web page triggers a web action that modifies global non-volatile variables.

### Main loop() function
Arduino continually calls the loop() function.
When the main loop() runs, some globals tell the program which routine to run,
and the globals for each routine are used.

##### server.handleClient();
This gets the current stuff from the embedded web server and does its work.
I'm guessing that the web handler stuffs the user's changed variables
into global non-volitile memory.

##### ArduinoOTA.handle();
The chip can be updated wirelessly through wifi. Very nice feature for an installation
that may not be within USB range of your development computer.

##### yield();
Yield time to the Arduino to do its internal work.
##### vTaskDelay(1 / portTICK_PERIOD_MS);
FreeRTOS yield (safer for C3 variant of Espressif esp32 microprocessor)

##### checkWiFiConnection();
Is this thing on?

##### isMappingMode (code removed)
Probably don't need any of this, since this installation has a static, unchanging,
glued-in-place arrangement of NeoPixels. Also, it doesn't yet work.

##### checkModeSwitch();
We need two of these, or one that sets two different modes.

##### if (modeSwitching)
This seems to be a delay for when modes are switching. I suppose to 
keep the display in "update" red pixel view while all the variables
and timing are switched over to the new settings.
We need to handle two sets of modes.

##### switch(currentMode)
This is a one-type-of-event switch/case statement.
Should each string have its own switch?
Should any change stop all, and change to new settings? (I think no).


### Called functions for modifying pixels.
The way the actual NeoPixels are changed is through function calls.

There are now two "strings" of NeoPixels, which are controlled separately.

#### The Color Channel
##### Static Christmas Color
Set the NeoPixels to a static representation of the colors painted on the train.
#### The Effects Channel
##### Static Wheels and Smoke
Set all these NeoPixels to white or goldish color for a simple solution.







I've got the wiring and power working, but now I need to program two channels of 
NeoPixels I've named 






Now I need to update these parts:
#### Currently has one selectable effect from a list of several different ones. 
I need to make two selections, one for COLOR and one for EFFECTS,
to run two different strings of NeoPixel lights.

