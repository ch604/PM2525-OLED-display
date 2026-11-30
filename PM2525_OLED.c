// This program converts the I2C display data of the Fluke/Philips PM2525 multimeter to SPI data for a modern OLED display. 
// Original by Alexis Kerambrun, Claude Alves
// Further optimization by Andrej Walilko

#include <Arduino.h>
#include <U8g2lib.h>
#include <SPI.h>
#include <Wire.h>

void receiveEvent(int count);
void transcode();
void DrawInvStr(int xpos, int ypos, const char *DispStr);
char sevenSeg2char(uint8_t input);

    // The ISR only fills rxFrame and sets flags; loop() copies it to frame[] and renders.
    volatile uint8_t rxFrame[20] = {255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255}; // written by the I2C ISR
    volatile uint8_t chunkMask = 0;    // bit0 = 22-byte chunk received, bit1 = 8-byte chunk received
    uint8_t frame[20]= {255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255,255} ; // working copy used by transcode()
    uint8_t lastFrame[20];             // what is currently on screen
    bool haveLast = false;             // false until the first frame has been drawn

    char value[8]={0,0,0,0,0,0,0,0};  // value to display 

// ************************* glyph definitions ***********************

   // Ohms glyph
    #define OMEGA_width 14
    #define OMEGA_height 16
    static const unsigned char OMEGA_bits[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0x01,
    0xf8, 0x07, 0x1c, 0x0e, 0x0c, 0x0c, 0x06, 0x18,
    0x06, 0x18, 0x06, 0x18, 0x06, 0x18, 0x0c, 0x0c,
    0x18, 0x06, 0x18, 0x06, 0x1e, 0x1e, 0x1e, 0x1e};
    
   // zap glyph
    #define ZAP_width 12
    #define ZAP_height 9
    static const unsigned char ZAP_bits[] PROGMEM = {
    0x00, 0x08, 0x00, 0x0c, 0x20, 0x06, 0x70, 0x03,
    0xd8, 0x01, 0x8d, 0x00, 0x07, 0x00, 0x07, 0x00,
    0x0f, 0x00}; 
     
 // S glyph
    #define S_width 5
    #define S_height 7
    static const unsigned char S_bits[] PROGMEM = {
    0x0e, 0x01, 0x01, 0x0e, 0x10, 0x10, 0x0e};

 // up arrow 2 ( on the top left corner
    #define UPARROW2_width 7
    #define UPARROW2_height 7
    static const unsigned char UPARROW2_bits[] PROGMEM = {
    0x08, 0x1c, 0x2a, 0x49, 0x08, 0x08, 0x08};
     
 // decimal dot  
    #define DP_width 2
    #define DP_height 2
    static const unsigned char DP_bits[] PROGMEM = {
    0x03, 0x03};
    
 // loudspeaker glyph 
    #define lsp_width 8
    #define lsp_height 7
    static const unsigned char lsp_bits[] PROGMEM = {
    0x60, 0x50, 0x4e, 0x46, 0x4e, 0x50, 0x60};

    
  // diode glyph
    #define diode_width 8
    #define diode_height 7
    static const unsigned char diode_bits[] PROGMEM = {
    0x00, 0x24, 0x34, 0xff, 0x34, 0x24, 0x00};

    // DC glyph
    #define DC_width 8
    #define DC_height 6
    static const unsigned char DC_bits[] PROGMEM = {
    0xff, 0x00, 0x00, 0xdb, 0x00, 0x00};
    
   // AC glyph
    #define AC_width 7
    #define AC_height 3
    static const unsigned char AC_bits[] PROGMEM = {
    0x06, 0x49, 0x30};

   // DC glygh on to of the AC symbol
    #define DCAC_width 7
    #define DCAC_height 1
    static const unsigned char DCAC_bits[] PROGMEM = {
    0x7f};

   // DOWN ARROW on upper right
    #define DNARROW_width 5
    #define DNARROW_height 3
    static const unsigned char DNARROW_bits[] PROGMEM = {
    0x11, 0x0a, 0x04};

   // UP ARROW on the upper right
    #define UPARROW_width 5
    #define UPARROW_height 3
    static const unsigned char UPARROW_bits[] PROGMEM = {
    0x04, 0x0a, 0x11};   

   // Z glyph
    #define Z_width 9
    #define Z_height 11
    static const unsigned char Z_bits[] PROGMEM = {
    0x00, 0x00, 0xfc, 0x00, 0x80, 0x00, 0x40, 0x00,
    0x20, 0x00, 0x10, 0x00, 0x08, 0x00, 0x04, 0x00,
    0x02, 0x00, 0x7e, 0x00, 0x00, 0x00};

   // function arrows at the bottom line (won't line up with the bezel though)
    #define FCTARROW_width 5
    #define FCTARROW_height 6
    static const unsigned char FCTARROW_bits[] PROGMEM = {
    0x04, 0x04, 0x04, 0x1f, 0x0e, 0x04};
    
   // rising edge 
    #define R_EDGE_width 14
    #define R_EDGE_height 16
    static const unsigned char R_EDGE_bits[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0x80, 0x0f, 0x80, 0x00,
    0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0xc0, 0x01,
    0xe0, 0x03, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00,
    0x80, 0x00, 0xfc, 0x00, 0x00, 0x00, 0x00, 0x00};

   // fallling edge 
    #define F_EDGE_width 14
    #define F_EDGE_height 16
    static const unsigned char F_EDGE_bits[] PROGMEM = {
    0x00, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x80, 0x00,
    0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0xe0, 0x03,
    0xc0, 0x01, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00,
    0x80, 0x00, 0x80, 0x0f, 0x00, 0x00, 0x00, 0x00};

   
// construtor usage U8G2_SSD1322_NHD_256X64_1_4W_HW_SPI(rotation, cs, dc [, reset]) [page buffer, size = 256 bytes]
// The _2_ variant (512 bytes) halves the draw passes but leaves only ~110 bytes of stack on a Nano, which is too risky.
    U8G2_SSD1322_NHD_256X64_1_4W_HW_SPI u8g2(U8G2_R2, 5, 3, 4); // OLED init


void setup(void) {
 u8g2.begin();
 u8g2.setFontMode(1);             // transparent font mode for all text
 u8g2.setBusClock(8000000);       // 8 MHz SPI (Nano max). If the display glitches, lower this.
//Serial.begin(9600);           // start serial interface for debugging purposes only .comment out in real life

  Wire.begin(0x38);                // i2c bus slave address #38 (defaut address of the PCF 8576) A4 is SDA A5 is SCL
  Wire.onReceive(receiveEvent); // register event

}
void loop(void){
  uint8_t ready;

  noInterrupts();
  ready = (chunkMask == 3);       // both chunks of a frame have arrived
  if (ready) {
    for (uint8_t k = 0; k < 20; k++) frame[k] = rxFrame[k];
    chunkMask = 0;
  }
  interrupts();

  if (ready && (!haveLast || memcmp(frame, lastFrame, 20) != 0)) {  // only redraw on change
    memcpy(lastFrame, frame, 20);
    haveLast = true;
    //unsigned long t0 = micros();
    transcode();
    //Serial.println(micros() - t0);   // render time in us, for profiling
  }
}
// the host drops a data frame every 30ms triggering an event . the received data are stored in frame[] in the right order
// then decoded to be displayed
//

// ************************* segment tables ***********************
// Each entry means: "if (frame[b] & m) draw this at x,y". Tables live in flash (PROGMEM) to save RAM.
#define Y0 13                         // y of the first text line

struct Lbl { uint8_t b, m, x, y; char s[7]; };                            // text label
struct Img { uint8_t b, m, x, y, w, h; const unsigned char *bits; };      // XBM glyph

// plain labels (small font)
static const Lbl LABELS[] PROGMEM = {
  {16,0x02,   0,Y0,    "REM"},   {16,0x20,  16,Y0,    "SRQ"},   {17,0x02,  32,Y0,    "LSTN"},
  {18,0x20,  52,Y0,    "TLK"},   {18,0x02,  68,Y0,    "ONLY"},
  { 2,0x10, 172,Y0+10, "2w"},    { 1,0x04, 180,Y0+10, "4w"},    { 2,0x40, 180,Y0+20, "HF"},
  {17,0x01,   0,Y0+50, "M RNG"}, {17,0x04,  24,Y0+50, "S TRG"}, {18,0x80,  52,Y0+50, "SPEED"},
  {19,0x80,  97,Y0+50, "FILT"},  {19,0x40, 117,Y0+50, "NULL"},  {19,0x01, 140,Y0+50, "HOLD"},
  {19,0x04, 160,Y0+50, "PROBE"}
};

// black-on-white labels
static const Lbl INV_LABELS[] PROGMEM = {
  { 1,0x01, 172,Y0,    "SHFT"},  { 1,0x20, 192,Y0,    "LIM"},   { 0,0x02, 208,Y0,    "DELTA%"},
  { 1,0x10, 192,Y0+10, "CAL"},   { 0,0x01, 212,Y0+10, "AX+B"},
  { 1,0x40, 192,Y0+20, "MIN"},   { 0,0x04, 212,Y0+20, "MAX"},
  { 1,0x80, 192,Y0+30, "READ"},  { 0,0x08, 212,Y0+30, "BURST"},
  { 0,0x10, 192,Y0+40, "SEQU"},  { 0,0x20, 212,Y0+40, "DELAY"},
  {17,0x10, 192,Y0+50, "ZERO"},  {17,0x20, 212,Y0+50, "SET"}
};

#define IMG(b,m,x,y,g) {b,m,x,y,g##_width,g##_height,g##_bits}
static const Img IMAGES[] PROGMEM = {
  IMG( 1,0x02, 160,Y0-6,  lsp),     IMG( 2,0x20, 160,Y0+4,  diode),
  IMG( 0,0x40, 180,Y0+29, AC),      IMG( 0,0x80, 180,Y0+36, DC),     IMG( 2,0x80, 180,Y0+26, DCAC),
  IMG( 2,0x01, 172,Y0+18, DNARROW), IMG( 2,0x02, 172,Y0+13, UPARROW), IMG( 2,0x04, 168,Y0+26, Z),
  // bottom line
  IMG(16,0x01,   0,Y0+6,  ZAP),     IMG(16,0x10,  18,Y0+6,  UPARROW2),
  IMG(17,0x08,  45,Y0+44, FCTARROW),IMG(18,0x08,  90,Y0+44, FCTARROW),
  IMG(19,0x10, 133,Y0+44, FCTARROW),IMG(19,0x08, 182,Y0+44, FCTARROW),
  IMG(19,0x02, 146,Y0+6,  S)
};

static const uint8_t BAR_MASK[8]   PROGMEM = {0x02,0x01,0x04,0x08,0x80,0x40,0x10,0x20}; // bargraph segment masks (same order in frame[8], then frame[7])
static const uint8_t SPEED_MASK[4] PROGMEM = {0x40,0x10,0x01,0x04};                     // SPEED 1..4
static const uint8_t DOT_BYTE[7]   PROGMEM = {16,14,13,12,11,10,9};                     // frame byte holding each decimal point

#define NELEM(a) (sizeof(a)/sizeof((a)[0]))

void transcode() {               // the host drops a data frame every 30ms. the received data are stored in frame[] in the right order
    const int yfirtsline = Y0;
    uint8_t  i, j;
    uint16_t  lvalintU16;

  u8g2.firstPage();
  do {

    u8g2.setFont(u8g2_font_tom_thumb_4x6_tr);   // font for the functions display

    for (i = 0; i < NELEM(LABELS); i++) {
      Lbl t; memcpy_P(&t, &LABELS[i], sizeof t);
      if (frame[t.b] & t.m) u8g2.drawStr(t.x, t.y, t.s);
    }

    // bargraph: Z1 marker, 15 dots, Z17 marker
    if (frame[19]&0x20) u8g2.drawGlyph(88, Y0, '|');
    for (i = 0; i < 16; i++) {
      if (frame[i < 8 ? 8 : 7] & pgm_read_byte(&BAR_MASK[i & 7]))
        u8g2.drawGlyph(92 + 4*i, Y0, i == 15 ? '|' : '.');
    }

    for (i = 0; i < 4; i++) { // SPEED 1..4
      if (frame[18] & pgm_read_byte(&SPEED_MASK[i])) u8g2.drawGlyph(72 + 4*i, Y0+50, '1' + i);
    }

    for (i = 0; i < NELEM(INV_LABELS); i++) {
      Lbl t; memcpy_P(&t, &INV_LABELS[i], sizeof t);
      if (frame[t.b] & t.m) DrawInvStr(t.x, t.y, t.s);
    }

    for (i = 0; i < NELEM(IMAGES); i++) {
      Img t; memcpy_P(&t, &IMAGES[i], sizeof t);
      if (frame[t.b] & t.m) u8g2.drawXBMP(t.x, t.y, t.w, t.h, t.bits);
    }

    // decimal points
    for (i = 0; i < 7; i++) {
      if (frame[pgm_read_byte(&DOT_BYTE[i])] & (i == 0 ? 0x80 : 0x08))
        u8g2.drawXBMP(20 + 17*i, Y0+34, DP_width, DP_height, DP_bits);
    }
    // if (frame[2]&0x08){u8g2.drawXBMP(20+12+(7*17), yfirtsline+34, DP_width, DP_height, DP_bits); // originally used to draw the legs
    //                   u8g2.drawXBMP(20+26+(7*17), yfirtsline+34, DP_width, DP_height, DP_bits);} // of the omega symbol useless here
        
    // second line actual value display + units

    u8g2.setFont(u8g2_font_inr19_mf); // font for value display 
     if (frame[16]&0x04){u8g2.drawStr(4,yfirtsline+36,"+" );} // polarity sign
    else if (frame[16]&0x40) {u8g2.drawStr(4,yfirtsline+36,"-");}
    
     j =0;

    for ( i=15; i>8 ; i--){
      value[j++] = ( sevenSeg2char(frame[i]&0xf7));
    }
    u8g2.drawStr(21,yfirtsline+36,value);
    

    // units prefix
    u8g2.setFont(u8g2_font_inr16_mf); // slightly smaller font for the units

        lvalintU16 = (uint16_t)frame[5];
        lvalintU16 = lvalintU16 << 8;
        lvalintU16 += (uint16_t)frame[6];

        switch(lvalintU16)
        {
        case 0x2288:
          u8g2.drawXBMP( 138, yfirtsline+20, R_EDGE_width, R_EDGE_height, R_EDGE_bits);
          value[0] = ' ';
          break;
        case 0x8282:
          u8g2.drawXBMP( 138, yfirtsline+20, F_EDGE_width, F_EDGE_height, F_EDGE_bits);
          value[0] = ' ';
          break;
        case 0x0145:
          value[0] = 'V';
          break;
        case 0xc080:
          value[0] = 0xb5; // micro
          break;
        case 0x4480:
          value[0] = 'n';
          break;
        case 0xD480:
          value[0] = 'd';
          break;
        case 0x0E80:
          value[0] = 'k';
          break;
        case 0x5125:
          value[0] = 'M';
          break;
        case 0x4494:
          value[0] = 'm';
          break;
        case 0x3600:
          value[0] = 0xB0; // '°'
          break;
        case 0xC7D3:
          value[0] = '%';
          break;
          default:
          value[0] = ' ';
        }

      // prefix
      
        lvalintU16 = (uint16_t)frame[3];
        lvalintU16 = lvalintU16 << 8;
        lvalintU16 += (uint16_t)frame[4];

        switch(lvalintU16)
        {
        case 0x2288:
          u8g2.drawXBMP( 152, yfirtsline+20, R_EDGE_width, R_EDGE_height, R_EDGE_bits);
          value[1] = ' ';
          break;
        case 0x8282:
          u8g2.drawXBMP( 152, yfirtsline+20, F_EDGE_width, F_EDGE_height, F_EDGE_bits);
          value[1] = ' ';
          break;
        case 0x217:
          value[1] = 'P';
          break;
        case 0x5415:
          value[1] = 'H';
          break;
        case 0x2017:
          value[1] = 'F';
          break;
        case 0xF68A:
          value[1] = 'B';
          break;
        case 0x0145:
          value[1] = 'V';
          break;
        case 0x7417:
          value[1] = 'A';
          break;
        case 0x7007:      // The omega symbol doesn't exist in the inconsolata font so let's make our own
          u8g2.drawXBMP( 152, yfirtsline+20, OMEGA_width, OMEGA_height, OMEGA_bits);
          value[1] = ' ';
          break;
        case 0xA00F:
          value[1] = 'C';
          break;
        default:
          value[1] = ' ';
        }

        value[2] = 0; // null terminated
          u8g2.drawStr(138,yfirtsline+36,value );

          
  } while ( u8g2.nextPage() );
}
// draw black on white text

void DrawInvStr ( int xpos , int ypos , const char *DispStr ) {
    u8g2.setDrawColor(1); /* color 1 for the box */
    u8g2.drawBox( xpos-2, ypos-6,((strlen(DispStr)*4)+2), 7);
    u8g2.setFont( u8g2_font_tom_thumb_4x6_tr);
    u8g2.setDrawColor(0);
    u8g2.drawStr( xpos,ypos,DispStr );
    u8g2.setDrawColor(1);
}

// function that executes whenever data is received from master
// this function is registered as an event, see setup()
// the total of data bytes is 20 ( 40 nibbles) are stored in the right order in the frame[] array the 

void receiveEvent(int count)  // count should be 22 bytes for the first chunk and 8 for the second. total transmission time 3.5 ms
{
  uint8_t idx = 0;                    // index for storing frames
  uint8_t data;

  while( Wire.available()) // store all the bytes into the buffer
  {
    data = Wire.read();

    if (idx > 4)                          // let's drop the 5 first commands
    {
       if ( count == 22)               // we onlty need 17 bytes (34 nibbles)  of data
       {
             rxFrame[idx-2] = data;        // get byte in buffer and store in an array from the index 3
       }


       if ( count == 8)                // same here we need 3 bytes ( 6 nibbles)
       {
             rxFrame[idx-5] = data;       // get byte in buffer and store in an array
        }
    }
       idx++;
   }
   // no drawing here: just flag which chunk arrived. loop() renders once both are in.
   if (count == 22)     chunkMask |= 1;
   else if (count == 8) chunkMask |= 2;
}


// seven segments to char conversion
char sevenSeg2char(uint8_t input)
{
  switch(input)
  {
  case 0x00:
    return ' ';
    break;
  case 0x01:
    return '-';
    break;
  case 0x02:
    return '\'';
    break;
  case 0x05:
    return 'R';
    break;
  case 0x08:
    return '.';
  case 0x12:
    return '\"';
    break;
  case 0x27:
    return 'F';
    break;
  case 0x35:
    return '?';
  case 0x37:
    return 'P';
    break;
  case 0x50:
    return '1';
    break;
  case 0x53:
    return '4';
    break;
  case 0x57:
    return 'H';
    break;
  case 0x70:
    return '7';
  case 0x73:
    return 'Q';
    break;
  case 0x76:
    return 'N';
    break;
  case 0x77:
    return 'A';
    break;
  case 0x80:
    return '_';
    break;
  case 0x81:
    return '=';
  case 0x86:
    return 'L';
  case 0x87:
    return 'T';
    break;
  case 0xA6:
    return 'C';
    break;
  case 0xA7:
    return 'E';
    break;
  case 0xB5:
    return '2';
    break;
  case 0xC7:
    return 'B';
    break;
  case 0xD3:
    return 'Y';
    break;
  case 0xD5:
    return 'D';
    break;
  case 0xD6:
    return 'U';
    break;
  case 0xE3:
    return '5';
    break;
  case 0xE6:
    return 'G';
    break;
  case 0xE7:
    return '6';
    break;
  case 0xF0:
    return ']';
    break;
  case 0xF1:
    return '3';
    break;
  case 0xF3:
    return '9';
    break;
  case 0xF4:
    return 'J';
    break;
  case 0xF5:
    return '@';
    break;
  case 0xF6:
    return 'O';
    break;
  case 0xF7:
    return '8';
    break;
  default:
    return '?';
  }
}
