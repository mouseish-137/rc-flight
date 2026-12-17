![Implementation Example](design.jpeg)

FlyIR enables you to fly an IR receiver equipped S107G RC helicopter with a nicer ELRS or S-FHSS equipped radio.  The build example below uses the R81 S-FHSS receiver from Radiomaster, but any SBUS or Inverted SBUS compatible receiver can be substituted in its place to use a protocol compatible with your transmitter.

Receiver option (select one)
---
[ ] 1x Radiomaster R81 V2 (S-FHSS)  
[ ] 1x STARTRC CR8 (ELRS)


Relay and standard 5v emitter  
---  
[ ] 1x Arduino Micro  
[ ] 3x 10 kΩ resistors (1/4W minimum)  
[ ] 1x 220 Ω resistor (1/4W minimum)  
[ ] 1x 47 Ω resistor (1/2W minimum)  
[ ] 3x 940nm IR Emitter LEDs  
[ ] 1x 2N2222A (or 2N3904) NPN transistor  
[ ] 1x IRLZ44N N-channel MOSFET  
  
  
Optional: Upgrade 12v multi-diode IR array  
---  
[ ] 3x 47 Ω resistors (1W minimum)  
[ ] 1x 220 µF – 470 µF electrolytic capacitor  
[ ] 12x 5mm 940nm IR Emitter LEDs  
[ ] 12V DC power source  
  
  
Build Description & Pinouts 
---
**A. SBUS Inverter (2N2222A or 2N3904)**  
  
This inverts the selected receiver's SBUS stream into standard 5V UART logic for the Micro's hardware Serial1 RX pin.  If your receiver offers Inverted SBUS output, enable it and skip this portion of the circuit.  For inverted SBUS use, feed your receiver's output pin directly into the receiver pin of the Arduino Micro.  The schematics directory of this repository includes a schematic for each protocol including the necessary inverter circuit for standard SBUS use cases.  
  
```Component / Pin	| 	 Connects To 	    | Notes  
----------------------------------------------------  
R81 5V (VCC)	|  	 Micro 5V   	    | Powers the receiver  
RX GND   | 	 Micro GND 	    | Common Ground  
RX SBUS 	| 10 kΩ resistor → NPN Base | Current-limits the base  
NPN Emitter	|  	 Micro GND 	    | Ground reference  
NPN Collector	| 	Micro Pin 0 (RX)    | Inverted SBUS into Serial1  
10 kΩ Pull-Up	| NPN Collector ↔ Micro 5V  | Pulls RX high when idle
```    
 
**B. MOSFET Driver (IRLZ44N on Pin 9)**  
  
Pin 9 (OC1A) is tied to hardware Timer1 for the 38 kHz carrier.  
  
```Component / Pin	| 	 Connects To 	         | Notes  
----------------------------------------------------  
Micro Pin 9	|  220 Ω resistor → MOSFET Gate  | Protects the output pin  
10 kΩ Pull-Down |     MOSFET Gate ↔ Micro GND    | Keeps the array off during boot/reset  
MOSFET Drain	| IR LED Cathode (–) / Array (–) | Low-side switch  
MOSFET Source	|        Micro GND       	 | Common ground  
NPN Collector	|     	Micro Pin 0 (RX)         | Inverted SBUS into Serial1  
10 kΩ Pull-Up	|    NPN Collector ↔ Micro 5V    | Pulls RX high when idle
```    
  
  
**C. Test-harness for 5v emitter**  
  
Wire these components and attach to the relay as indicated in the scchematic diagram  
Micro 5V → 47 Ω resistor → LED 1 Anode (+) → LED 1 Cathode (–) → LED 2 Anode (+) → LED 2 Cathode (–) → MOSFET Drain  


**D. Optional: 12V IR Array Layout (12-LED Flood)**  
  
The 12v array provides an IR flood from 12 separate IR emitters which improves lock on the model as it flies around a room with line-of-sight obstacles.  Once built, disconnect the 5v test LEDs from the MOSFET Drain and wire the 12V array as 3 parallel strings of 4 LEDs in series.


```Connection Point	| 		 Connects To 	        | Notes
-------------------------------------------------------------------------------------
12V Barrel Jack (+)	| Cap (+) AND all three 47 Ω resistors  | 12V supply rail
12V Barrel Jack (–)	| Cap (–) AND MOSFET Source / Micro GND | Must share ground with the Micro
220–470 µF Cap		| 	Across 12V (+) and GND (–)	| Buffers the 38 kHz current pulses (observe polarity)
Each String (×3)	| 		See Appendix A		| 4 LEDs in series per string
All 3 String Ends	| 	Tied together → MOSFET Drain	| Switched to ground by the IRLZ44N
```  
  
  
Appendix A: 47 Ω resistor → LED 1 (+) → (–) → LED 2 (+) → (–) → LED 3 (+) → (–) → LED 4 (+) → (–)
