Object finder: phased array = ANGLE, HC-SR04 (its own transmitter + receiver) = DISTANCE
Arduino Uno / Nano (ATmega328P, 16 MHz). Viewer: scanner_view.html

Wiring
  HC-SR04 : VCC -> 5V, GND -> GND, Trig -> D2, Echo -> D3. Leave BOTH its
            transducers connected, the module works normally here.
  Array   : 5 transmit channels on D9..D13 (list below), each transducer between
            its pin and GND. ch0 = D9 ... ch4 = D13, in physical order.
  Put the HC-SR04 right beside the array (5-10 cm), both facing forward at the
  same height. A strip of foam between them helps.

  <img width="1280" height="960" alt="sonar-system-wiring" src="https://github.com/user-attachments/assets/69250974-1ab7-48fb-b191-e273fafe62ec" />


HOW IT WORKS
  1. DISTANCE. The HC-SR04 is used the normal way: Trig pulse, then Echo is high
     for the round-trip time t of its own echo. Distance d = v * t / 2
     (v = speed of sound, /2 because the sound travels there and back).
     Five shots, median taken. This gives the range of the nearest object.
  2. ANGLE. The array has no receiver of its own, so the HC-SR04's receiver is
     used as a detector for the array's beam. The array fires a steered burst
     slightly BEFORE the module is triggered, timed (from the distance found in
     step 1) so the array's echo reaches the receiver at about 40% of the
     module's own echo time. If the beam points at the object, the strong echo
     of the array ends the Echo pulse early. If the beam points elsewhere,
     Echo ends at its normal time (the module's own echo). Early end = "hit".
     This is done for every steering angle, with shorter and shorter bursts, so
     the angle where even the shortest burst hits is the strongest direction.
     The scan is done twice and the scores are added up, and the burst length
     adapts to the distance: far objects get long bursts (up to 1.2 ms) because
     a weak echo needs a long burst to charge the receiver above the module's
     detection threshold.
     The angle of the object is the centre of gravity of the hits, and the
     spread of the hits is sent as a measure of how sure the angle is.
  3. A text line with distance, angle and angle spread is sent after every scan.

LIMITS (be aware)
  * The object must be about 30 cm or farther, otherwise the array's burst has
    no time to finish before the module starts listening. Closer than 25 cm the
    angle is reported as unknown (the distance is still given).
  * It finds ONE object, the one the HC-SR04 measures (the nearest in its beam).
  * The array beam is wide (5 elements), so the angle is only good to a few degrees.
  * The array is a weak sound source (5 V logic, 5 channels). The farther the
    object, the weaker its echo and the fewer angles are heard, so the angle gets
    less sure with range (the spread value shows it). A driver chip (e.g. MAX232
    for +-10 V), more channels (up to 8) and a big flat target all help a lot.
  * The module only says "echo / no echo". If hits look random, run the checks in
    the Serial Monitor (the lines starting with # show every raw shot).
  * A scan takes about 2-3 seconds.

SERIAL (115200 baud). Output lines:
    SCAN <dist mm> <angle in tenths of a degree, -999 = unknown> <echo us>
         <angle spread in tenths of a degree> <scores per steering angle>
    MSG <text>      status / warnings
    # ...           debug details, ignored by the viewer
  Input: send  c300  (distance in mm) with a flat object at that known distance to
  correct a constant distance offset.
         send  mb / ma / md  for mode both / angle only / distance only.
         send  set <name> <value>  to change a setting while running (the viewer
         does this from its sliders): passes 1-6, levels 2-6, group 1-30,
         maxburst 8-48 (periods), aim 20-70 (%), hitmin 2-40 (%), hitmax 50-95 (%),
         offset -1500..1500 (us). Settings are lost when the Arduino restarts.
  Distance only skips the angle scan, so it updates much faster (about 0.5 s).


WEBSITE LOOK:
<img width="1166" height="744" alt="image" src="https://github.com/user-attachments/assets/29fe24bb-b540-4d07-8305-d1557957aca9" />

