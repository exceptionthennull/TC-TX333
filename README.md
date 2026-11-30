# TC-TX333
Control a Sony TC-TX333 tape deck over S-Link from MicroPython/Python.

Connect pin 3 by default of your ESP32C3 (or whatever) to the middle pin of the 3-pin tape control wire.

This file then exposes a Python library of functions to record, play, rewind etc.

TO DO: Find the code to stop recording/playback. Testing is underway, but this is proving difficult to automate reverse-engineering by brute force. Ideas and change requests welcome!
