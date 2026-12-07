// update 12/6/2026, remeasured timing from a genuine TXU6 temp sensor *working*
// "1" = 650 us HIGH, 1000 us LOW, "0" = 1450 us HIGH, 1000 us (low), with active low receiver.
// This demo program displays integer data on a LaCrosse 9611
// Weather station, emulating the LaCrosse TX6U remote temperature
// transmitter. A 434 MHz transmitter module is required, with
// the data line connected to A3
//
// weather station: http://www.lacrossetechnology.com/9611/
//
// reverse engineering of message encoding for LaCrosse sensors TX3 and TX29:
// http://www.f6fbb.org/domo/sensors/tx3_th.php
//
// The LaCrosse Tx6U message protocol is essentially identical
// to that of the TX3, but the parity bit is calculated from only
// the first three BCD digits of the message payload.
// valid data 0 to 999 BCD, temperature is in degrees C*10 + 500 (so, -50 to 49 C)
// humidity readings are not biased, BCD digits 0 to 999 in percent*10

// sample valid TX6U messages 20.1 C and 8.6 C
//char msg1[]={0x0,0xa,0x0,0xf,0x0,0x7,0x0,0x1,0x7,0x0,0x8};
//char msg2[]={0x0,0xa,0x0,0xf,0x1,0x5,0x8,0x6,0x5,0x8,0xa};

unsigned long msg_timer=11000; //milliseconds between transmissions
unsigned long msg_gap=32; //gap between packets

int led = LED_BUILTIN;
int tx = 3;  //data out to 434 MHz transmitter
char buf[11]; //message to be built

void setup() {

  pinMode(led,OUTPUT);
  pinMode(tx, OUTPUT);
 }

void make_message(int num) {
  
  // make up a TX6U temperature message from the integer in range -500 to 499

  // parity table  0 1 2 3 4 5 6 7 8 9
  char   ptable[]={
    0,1,1,2,1,2,2,3,1,2  }; //number of bits set
  int p;  //parity bit
  char h,t,d;  //hundreds,tens,digits

  p=0; //clear parity

  // preamble
  buf[0] = 0;
  buf[1] = 0xa;  //message length and start bits
  buf[2] = 0x0;    //type 0=temperature e=humidity
  buf[3] = 0xb;  //device ID 0x58 (arbitrary)
  buf[4] = 0x0;  //bottom bit is parity

  // encode the integer
  num = num+500;
  h = num/100;
  buf[5] = h;  //save hundreds
  p += ptable[h];  //update parity calculation
  num = num - h*100;
  t = num/10;
  buf[6] = t; //save tens
  p += ptable[t];  //update parity
  d = num - t*10;
  buf[7] = d; //save digits
  p += ptable[d];
  buf[8] = h; //second copy of hundreds digit
  buf[9] = t; //second copy of tens digit

  //if value parity odd, set message parity bit
  if ( (p&1) == 1) buf[4] |= 1; 
  //calculate and store checksum
  buf[10] = (buf[1]+buf[3]+buf[4]+buf[5]+buf[6]+buf[7]+buf[8]+buf[9])&0x0F;
}

void send_one(void) { 
  digitalWrite(tx,1);
  delayMicroseconds(650);
  digitalWrite(tx,0);
  delayMicroseconds(1000);
}

void send_zero(void) { 
  digitalWrite(tx,1);
  delayMicroseconds(1450);
  digitalWrite(tx,0);
  delayMicroseconds(1000);
}

void send_burst(char *msg) {
  char i,c;
  
  digitalWrite(led,1);
  
  for(i=0; i<12; i++) {

    c = *msg++;  //values in lower 4 bits

    //unroll inner loop, send a quartet

    if(c&8) send_one();
    else send_zero();
    if(c&4) send_one();
    else send_zero();
    if(c&2) send_one();
    else send_zero();
    if(c&1) send_one(); 
    else send_zero(); 
  }
  digitalWrite(led,0);
}

void send_message(int num) {
  make_message(num);
  send_burst(buf);
  delay(msg_gap);
  send_burst(buf);
}

void loop() {
  int i,j;

// sends values -500 to <500 in infinite loop for testing

  while(1) {
    for (i=-500; i<500; i+=10) {
      send_message(i);   //TX6U sends messages every ~11 seconds
      delay(msg_timer); 
    }
  }
}   
