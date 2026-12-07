// update 12/5/2026 after remeasuring timing of genuine TX6U, *working*
// bit timing: "1" = 650 us high, 1000 us low, 0 = 1450 us high, 1000 us low (output of active low receiver)
// update 1/8/2019 tank monitor, working
// receives and decodes LaCrosse TX6U temp sensor (433 MHz)
// S. James Remington 11/2017
// For message structure see http://www.f6fbb.org/domo/sensors/tx3_th.php

//#define VERBOSE   //uncomment this define to enable detailed error logging

#define RF_IN   (1<<PD2)   //RF data in PORTD, PD2, (Arduino digital pin 2)
#define LED      (1<<PB5)  // digital pin 13
#define BUFSZ 10

char buf[BUFSZ + 1]; //character packet buffer
unsigned long total = 0, totalGood = 0, ErrTypeCount[4] = {0};

// parity table for BCD digits 0 to 9
char   ptable[] = {0, 1, 1, 2, 1, 2, 2, 3, 1, 2}; //# bits set in BCD nibble

unsigned char Bit, BitCnt, ErrCnt, ErrCode, BufPtr;
unsigned char c, idx;
unsigned char BitTime, sensor_id;
signed int tempc, tempf;
int p; //parity bit for data digits

// skip repeated messages in a single transmission
unsigned long LastMsgPrint = 0;
unsigned long MsgPrintInterval = 2000UL; //messages spaced at greater intervals
unsigned int lastGoodMsg = 0;  //seconds

void setup() {
  Serial.begin(115200);
  Serial.println("TX6U-rx 12/05/2026");

  TCCR2A = 0; //normal counter mode
  TCCR2B = (1 << CS22) | (1 << CS20);    //Timer2 prescaler = CPU clock/128 = 8 usec ticks
}

void loop() {

  PORTB &= ~LED; //LED off
  ErrCode = 0;

  //
  //  loop: wait for possible transmissions.
  //

  while (1)
  {
    while ((PIND & RF_IN == 0));     //wait for HIGH

    TCNT2 = 0;                         //zero 8 usec counter
    while (PIND & RF_IN);    //wait for LOW, time the HIGH pulse

    if (TCNT2 > 172) break;             //got long RF pulse (expect ~ 182 ticks = 1450 us)
  }

  if (TCNT2 > 192) return;      //probably not LaCrosse protocol


  ErrCnt = 0;
  PORTB |= LED;

  //  possible start of packet,Check for rest of preamble (3 more zero bits)

  for (idx = 0; idx < 3; idx++)
  {

    TCNT2 = 0;
    while ((PIND & RF_IN) == LOW);  //time LOW period, expect 1 ms = 125 ticks
    BitTime = TCNT2;

    if ((BitTime < 115) || (BitTime > 135)) ErrCnt++;

    TCNT2 = 0;
    while (PIND & RF_IN);  //time the HIGH period, expect ~1.45 ms ~ 182 ticks
    BitTime = TCNT2;

    if ((BitTime < 172) || (BitTime > 192)) ErrCnt++;

  }

  if (ErrCnt > 0) return;  //glitchy preamble, or not LaCrosse protocol

  // attempt to read and decode packet

  BitCnt = 0;
  BufPtr = 0;
  c = 0;
  total++;
  while (BitCnt < 40)               //0 to 39
  {
    PORTB |= LED;               //led on

    while ((PIND & RF_IN) == 0);  //wait for HIGH, expect 1 ms = 125 ticks

    TCNT2 = 0;                      //time the HIGH pulse
    while (PIND & RF_IN);  //wait for off, expect 0.65 ms = 1 or 1.45 ms = 0
    BitTime = TCNT2;

    Bit = 0;
    if (BitTime < 132) Bit = 1;      // ~ bisect 0/1 timing (measured 82/182 ticks)

    c = (c << 1) | Bit;           //get bit, LSB first

    BitCnt++;

    if (BitCnt % 4 == 0) //remainder modulo 4
    {
      buf[BufPtr++] = c; //got 4 bits, store nibble in buf[]
      c = 0;
    }

  }   //end while BitCnt

  BufPtr--;            //point to last character in buffer

  //   check message integrity
  //  Lacrosse TX6U, TX3, version 1: 10 nibbles, start nibble = 0x0a

  if (buf[0] != 10) {
    ErrCode |= 1;  //not start 'a'
    ErrTypeCount[0]++;
  }
  if (buf[1] !=  0) {
    ErrCode |= 2;  //not a temperature sensor (humidity = 'e')
    ErrTypeCount[1]++;
  }

  //  checksum

  c = 0;
  for (idx = 0; idx < BufPtr; idx++) c += buf[idx]; // add chars in first 9 positions

  if ( (c & 0x0F) != buf[BufPtr]) {
    ErrCode |= 4 ;  //checksum doesn't match
    ErrTypeCount[2]++;
  }

  // check that first two digits of temperature are repeated

  if ( (buf[4] != buf[7]) || (buf[5] != buf[8]) ) {
    ErrCode |= 8;  // don't repeat
    ErrTypeCount[3]++;
  }

  p = ptable[buf[4]] + ptable[buf[5]] + ptable[buf[6]]; //calculate data parity
  if ( (p & 1) != (buf[3] & 1) ) {
    ErrCode |= 16;  //parity error
    ErrTypeCount[3]++;
  }

  PINB &= ~LED;   //LED off
  // done decoding RF

  if ( ErrCode != 0 ) return;

  totalGood++;
  sensor_id = ( (buf[2] << 4) | ((buf[3] & 0x0E) >> 1) ) >> 1;

  tempc = 100 * ((int) buf[4]) + 10 * ((int) buf[5]) + (int) buf[6]; //celcius*10
  tempc = tempc - 500;              //subtract offset applied by sensor
  tempf = (tempc * 90 + 25) / 50 + 320; //deg F*10 rounded up for positive temperatures

#ifdef VERBOSE
  //   convert entire message to ASCII hex for possible display
  for ( idx = 0; idx <= BufPtr; idx++)
  {
    c = buf[idx];
    if (c < 10) c += '0';   else c += 'a' - 10;
    buf[idx] = c;
  } //end for idx
  buf[BufPtr + 1] = 0;       //end the string
#endif

  if (millis() - LastMsgPrint > MsgPrintInterval) { //skip second copy if first was printed
    LastMsgPrint = millis(); //save the time
    unsigned int seconds = LastMsgPrint / 1000;
    // report
    Serial.print(tempc);  //deg C*10
    Serial.print(", 0x");
    Serial.print(sensor_id, HEX);
    Serial.print(", ");
    Serial.print(seconds - lastGoodMsg); //time since last report
    lastGoodMsg = seconds;
#ifdef VERBOSE
    Serial.print(", ");
    Serial.print(total);  //total passed preamble screening
    Serial.print(", ");
    Serial.print(totalGood); //total passed error checks
    for (int i = 0; i < 4; i++) {
      Serial.print(", ");
      Serial.print(ErrTypeCount[i]); //error counts: missing 'a', wrong sensor type, checksum error, data parity error
    }
    //      Serial.print(", ");
    //      Serial.print(buf);  //print the current (valid) message in ASCII
#endif
    Serial.println();
  }
}
