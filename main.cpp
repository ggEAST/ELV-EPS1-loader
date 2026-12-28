//**********************************************************
// Name  : main.c (Intel-Hex converter / EPS1-loader)
// Func. : HEX-record >> EPS1 protocol (Win32 Console App) 
// Ctrl. : Philips 80C52 ELV9996 EPS1 (ELV EpromSimulator)
// App.  : load EPS1 via V24 (RS232)
// Author: GG
// Org.  : EAST ;) , 13.08.2013 (C) 2014 (translation into English: 2026)
// Docs  : EPR_SIM.HLP\Datenübertragungsformat describing the data transfer format
//          (EPR_SIM.HLP - German help file, part of the Win32 software from ELV),
//         Assembly instructions EPS1_KM_G_020115.pdf
//         ELV journal 2/99 (according to PDF above -> white text on white background)
//         ELV journal 4/99 (part 3, and RAM simulator add-on boards 6264/62256/62100)
// Changes:
//        2716 emulation (defining a fixed offset 0x2800)
//        wake up EPS1 via DTR 100ms low & >100ms high
//**********************************************************
#define  _CRT_SECURE_NO_WARNINGS // fopen >> fopen_s
#include <conio.h>
#include <stdio.h>
#include <string.h>
#include <dos.h>
#include <windows.h>


#define MAX_MEMORY   0x10000L
#define RAM_END     (MAX_MEMORY-1)

//*******************************************************************************

// EPS1 hardware
// pin1   &   pin31 n.c.
// pin30  &   pin32 5V
// pin2 A16 & pin3 A15, each with 47k pull-down onboard

// Adapter for 2716  >>>>  offset 0x2800
// pin25 A11 5V (2732.A11 >> 2716.PGM 5V)
// pin28 A13 5V >> pin30 (connecting Vcc pin24 of 2716 socket to pin30 & 32)
// pin4 A12 & pin29 A14 with common 33k pull-down (connect pin3 with pin4 ??)

//*******************************************************************************
#define offs 0x2800  // load at address 0x2800 (A13 High & A11 High)

typedef unsigned char byte;
typedef unsigned char word[2]; //unsigned short
typedef unsigned char ulong[4];


//*******************************************************************************

// Protocol:  8bit ASCII with code shifting (+16) for SOH/EOT/DLE (when transmitting)
//            or STX/ETX/DLE (when receiving) by inserting DLE (data link escape) before shifted codes
// Hardware
// parameters: 9600bd (@start), odd parity, one stop bit, no hardware flow control
//            (DTR set -> device reset; DTR clr; wait 200ms; max. 1s to connect)
//*******************************************************************************
      // NUL 0
#define  SOH  1  // start of header
#define  STX  2  // start of text
#define  ETX  3  //  end  of text
#define  EOT  4  //  end  of transmission
      // ENQ  5  // enquiry
#define  ACK  6  // acknowledge
      // BEL  7  // bell
      // BS   8  // backspace
      // HT   9  // horizontal tab
      // LF   10 // line feed
      // VT   11 // vertical tab
      // FF   12 // form feed
      // CR   13 // carriage return
      // SO   14 // shift out
      // SI   15 // shift in
#define  DLE  16 // data link escape
#define  DC1  17  // SOH+DLE
#define  DC2  18  // STX+DLE
#define  DC3  19  // ETX+DLE
#define  DC4  20  // EOT+DLE
#define  NAK  21 // no acknowledge
      // ESC  27 // escape
#define SPACE 32  // DLE+DLE

// PC to EPS1:      <SOH>,[data],<CRCH/L>,<EOT>              // 16bit CRC (X16+X12+X5+1) including header(SOH,STX/ACK/NAK) and data w/o DLEs
// EPS1 response:   <STX>,<ACK>,[response],<CRCH/L>,<ETX>
//                  <STX>,<NAK>,[errornum],<CRCH/L>,<ETX>    // errornum: '0' parity error; '1' illegal/unknown cmd; '2' buffer overrun;
                                                             //           '3' CRC16 error;  '4' parameter error

// PC commands
#define CMD_WBLK0   '0' // <AdrLow>,<AdrHigh>,<64Byte data> . . write block 0 (0..FFFF)
#define CMD_WBLK1   '1' // <AdrLow>,<AdrHigh>,<64Byte data>     write block 1 (10000..1FFFF)
#define CMD_WBLK32  '2' // <AdrLow>,<AdrHigh>,<64Byte data> . . write both blocks (copy block 0..7FFF to 8000..FFFF)
#define CMD_RBLK0   '8' // <AdrLow>,<AdrHigh>,<bsize <= 64>     read block 0
#define CMD_RBLK1   '9' // <AdrLow>,<AdrHigh>,<bsize <= 64> . . read block 1
#define CMD_BAUDR   'B' // <'0'..'6'>                           set baud 4800,9600,14400,19200,28800,38400,57600 (ACK before BR change)
#define CMD_RESET   'R' // <'0'..'3'> . . . . . . . . . . . . . reset    none,res,/res,both active
#define CMD_TIMEOUT 'T' // <0,1..255>                           timeout  off, x*20ms
#define CMD_PWRDWN  'P' //  . . . . . . . . . . . . . . . . . . power down (reset off)
#define CMD_INIT    'I' // <byte>                               init RAM memset(0,0x1FFFF,byte) sends ACK after INIT complete (approx. 100ms delayed)

const unsigned char cmdTimeoutOff[6]={SOH,CMD_TIMEOUT,0,0xF5,0x4B,EOT};
const unsigned char cmdPowerDown[5]={SOH,CMD_PWRDWN,0x69,0xC4,EOT};
const unsigned char cmdResetOn[6]={SOH,CMD_RESET,'3',0x59,0xDD,EOT};
const unsigned char cmdFillFF[6]={SOH,CMD_INIT,255,0x9E,0x94,EOT};
const unsigned char cmdFill0[6]={SOH,CMD_INIT,0,0x80,0x64,EOT};

/* EPS1 Response
const unsigned char noErrorResponse[5]={STX,ACK,6,0xA4,ETX};     // Response: no error
const unsigned char errParamWrng[6]={STX,NAK,'4',0xE4,0x31,ETX}; // Response: parameter not valid error or too many params (Reset '4'..)
const unsigned char errCRCfailed[6]={STX,NAK,'3',0x94,0xD6,ETX}; // Response: CRC error
const unsigned char errBufferOvr[6]={STX,NAK,'2',0x84,0xF7,ETX}; // Response: buffer overrun error (incl. SOH & EOT max. 71 chars w/o DLEs)
const unsigned char errNoCommand[6]={STX,NAK,'1',0xB4,0x94,ETX}; // Response: illegal command error
const unsigned char errParityErr[6]={STX,NAK,'0',0xA4,0xB5,ETX}; // Response: parity error
*/

//*******************************************************************************
//*******************************************************************************


HANDLE hPort;                        // COM
DWORD comResult;
COMMTIMEOUTS comTimeout={4, 2, 70, 0, 0}; // 4ms between chars; n*2ms + 70ms
DCB  DeviceCon;
char * comInterface;

FILE * input;

char LineBuffer[200];                // 64 bytes / HEX-record
short int BufferSrc[MAX_MEMORY];     // RAM (1 word per byte)

unsigned char byteHRecChecksum;      // HEX-record checksum for one line


//*******************************************************************************

//    CRC16   Checksum

//*******************************************************************************
/*
 * this source is part of the linux kernel distribution (crc16.c from sdcc)
 * Copyright is held by AT&T.
 *	Calculate a 16-bit CRC checksum using ITU-T V.41 polynomial.
 *	The OSTA-UDF(tm) 1.50 standard states that using CRCs is mandatory.
 *	The polynomial used is:	x^16 + x^12 + x^5 + 1
 */

unsigned crc_table[256];

unsigned crc16(const unsigned char *data, unsigned size) // works
 {
  unsigned crc=0;

  if(size) do
    crc = crc_table[(crc >> 8 ^ *(data++)) & 0xffU] ^ (crc << 8);
  while (--size);
  return (unsigned short)crc;
 }

void genCrcTable(unsigned poly) // works (table is valid)
 {
  unsigned i, n, crc;

  for (n = 0; n < 256; n++)
   {
    crc = n << 8;
    for (i = 0; i < 8; i++)
     {
      if(crc & 0x8000U) crc = (crc << 1) ^ poly;
      else            crc <<= 1;
      crc &= 0xFFFFU;
     }
    crc_table[n]=crc;  // _cprintf("error %d %x!=%x\r\n", n, crc_table[n], crc);
   }
 }
//*******************************************************************************
// end of "linux kernel" (code from sdcc)
//*******************************************************************************




//*******************************************************************************
// send a byte sequence (&cmd, sizeof(cmd)) -> return 0 on error
//  and
// read returned response into LineBuffer
//      evaluate response to cmd '8' & '9': LineBuffer[] processed data
//                                          return       sizeof(data)
//      evaluate response to cmd '0'-'2'/'B'/'I'/'P'/'R'/'T':
//                                          Response ACK -> return n; (len cmd)
//                                          Response NAK -> return 0;
//*******************************************************************************

int writeCmd(const unsigned char* cmd, unsigned n)
 {
  unsigned i=3, j, m; // retry

  do
   {
    WriteFile(hPort, cmd, n, &comResult, NULL);
    FlushFileBuffers(hPort); // only the buffer of device driver
    if(comResult!=n) {_cprintf("Error writing to COM port\n"); return 0;}

    j=3;m=0;
    do
     {
      ReadFile(hPort,&LineBuffer[m], sizeof(LineBuffer)-m, &comResult, NULL);   // waits max. 74ms
      if(comResult>0)
       {
        if((m+=comResult)>sizeof(LineBuffer)) {_cprintf("Error: comResult %x\n", comResult); return 0;}
        if(m>4) if(LineBuffer[m-1]==(char)ETX) goto checkResult;
       }
      Sleep(10); // unnecessary, but causes no problems either (due to EvtChar ETX, all bytes should actually be read at once)
     }while(--j);

    if(m<5) goto resetRxBuf;
    if(LineBuffer[m-1]!=(char)ETX) goto resetRxBuf;
checkResult:
//////////////////////// Read data block ////////////////////////
    if((*(cmd+1)&(unsigned char)0xFE) == '8')    // cmd '8' & '9' read block
     {
      unsigned char c;
      unsigned pos;

      j=m-1; // skip ETX
      do
       {
        if((c=LineBuffer[--j])==ETX) goto error; 
        if(c==STX) goto foundStart;
       }while(j);
      goto error;

foundStart:
      pos=0;
      m-=j+1;
      if(m<5)                        goto error; // STX+ACK+data+CRCH+CRCL(+ETX)

      do
       {
        c=LineBuffer[j++];
        if(c==DLE)
         {
          if(!--m)                   goto error; // no more data
          if((c=LineBuffer[j++])<16) goto error;
          c-=16;
         }
        LineBuffer[pos++]=c;
       }while(--m);

    //  if(crc16((unsigned char*)&LineBuffer[0], pos)==0)  return pos-2; // CRC16==0 should work also
      m=(unsigned char)LineBuffer[pos-1];        // CRCL
      m+=(unsigned)LineBuffer[pos-=2]<<8;        // CRCH       (pos -= 2; !!!!)

      if(crc16((unsigned char*)&LineBuffer[0], pos)==m)  return pos;
      goto error;
     }
    else
//////////////////////// Response to write data block ('0'-'2') or to cmd 'B/I/P/R/T' ////////////////////////
    if(*(unsigned long*)&LineBuffer[m-5] == (0xA4060000L + (unsigned)ACK*256+STX))  return n;
    
//  if(LineBuffer[m-5]==NAK && LineBuffer[m-4]!='3') printHex((unsigned char*)&LineBuffer[0], m);
    if(m>5) if(*(unsigned short*)&LineBuffer[m-6] == STX + NAK*256)  _cprintf("%c",LineBuffer[m-4]);
error:
    Sleep(10); // synchronize after error
resetRxBuf:
    PurgeComm( hPort, /*PURGE_TXABORT |*/ PURGE_RXABORT | /*PURGE_TXCLEAR |*/ PURGE_RXCLEAR ) ;

   }while(--i); // retry
  return 0;     // error
 }


//*******************************************************************************
// send data block s(SOH, cmd, addr.l, addr.h, data 1..n, CRCH, CRCL), sizeof(s)
//*******************************************************************************

int sendBlock( char* s, unsigned m ) // buffer 's' already contains SOH because CRC16(s,m-2) gets everything except CRCH/L and EOT
 {
  unsigned n=2;
  unsigned char c;
  unsigned char line[128+8+3]; // 64 bytes with 64 DLEs, 4 bytes addr and CRC16 with 4 DLEs, 3 bytes cmd and ctl

  if(m<4 || m>64+6 || *s++!=SOH) return 0; // 64 bytes data, 4 bytes addr and CRC16, 2 bytes SOH and cmd
  line[0] = SOH;
  line[1] = *s++; // cmd '0' .. '2'
  m-=2;

  do
   {
    c=*s++;
    if(c==DLE||c==EOT||c==SOH) {line[n++]=DLE;c+=16;} // c + DLE
    line[n++]=c;
    if(!--m) break;
   } while (n<sizeof(line)-2); // space for DLE+'c'+EOT

  line[n++]=EOT; // EOT is appended only here and is not included in byte count m

  if(writeCmd(line, n)==n) {_cprintf("."); return n;} // ok
                            _cprintf("!"); return 0;  // error
 }


//////////////// hexadecimal digit to binary ////////////////

// Input:  ASCII chars '0'..'9'; 'a'..'f'; 'A'..'F'

// Result: 0..15 corresponding to HEX digit
//            -1 all other chars 

/////////////////////////////////////////////////////////////

char hexDigit2bin(register char c)
 {
  if(c>='A')                         //          A........f
   {
    if(c>='a')                       //
     {
      if(c<='f') return c-('a'-10);  //                a..f
      else       return -1;          // >f
     }
    if(c<='F')   return c-('A'-10);  //          A..F
    else         return -1;          // >F <a
   }
  if(c>='0')                         //    0.....A
   {
    if(c<='9')   return c-'0';       //    0..9
   }
  return -1;                         // <0 >9 <A
 }

/////////////////// hexadecimal to binary ///////////////////

// Input:
//   line : pointer to string ('0'..'9', 'A'..'F', 'a'..'f')
//          w/o spaces, no terminating null needed or wanted
//   size : number of digits in string

// Result:
//   function result returned:
//           positive number if "size"(<8) valid chars are in "line"
//           -1 on error
//   global byteHRecChecksum:
//           will be increased by the value of every converted byte
//           (odd-length strings are right-aligned and zero-extended before summing them up
//           if returned result -1: checksum is not valid)

/////////////////////////////////////////////////////////////

long hex2bin(char * line, char size)
 {
  long temp=0;

  while(size-- > 0) // immediately decremented after comparing to 0
   {
    temp=(temp<<4) | (long)hexDigit2bin(*(line++));

    if(!(size&1))  byteHRecChecksum+=(unsigned char)temp;
   }
  return temp;
 }

void printHex(unsigned char* s, unsigned n)
 {
  if(n)
   {
    if(--n) do _cprintf(" %02x,", *s++); while(--n);
    _cprintf(" %02x\r\n", *s);
   }
 }

//////////////////////////////////////////////////////////

//  M A I N

//  Read Intel HEX file; open COM port; send data

//  Input:
//       HEX records of random size and order

//  Processing:
//       Binary conversion

//  Output:
//       Send binary data to EPS1 in 2716 configuration
//                       (with address offset 0x2800)
//       Switch EPS1 into power-down mode (release reset)

//////////////////////////////////////////////////////////

void main(int argc, char *argv[], char * envp[])
{
 long address;
 unsigned int error, i, j, lineNr, byteCnt;
 unsigned int temp;

 error=0;
 lineNr=0;

 _cprintf("EPS1 loader V1.0b\n");
 _cprintf("Programming the EPS1(80C52 ELV9996) memory with Intel Hex files\n");
 _cprintf("Author: GG, EAST  (C) 2013/2026\n");
 genCrcTable(0x1021);

 if(argc!=3)
  {
   _cprintf("Error in command line, %d instead of 2 parameters: <COMx:> <SrcFile>\n", argc-1);
   goto error_noClose;
  }

/* if(argc>3)
  {
   sscanf(argv[3], "%x", &offs)
  }*/

 memset(BufferSrc, -1, sizeof(BufferSrc));

 comInterface=argv[1];
 input = fopen(argv[2], "rt"); // text mode
 if(!input)
  {
   _cprintf("Error, file not found or file-open(%s) failed!\n", argv[2]);
   goto error_noClose;
  }
 else
  {
   lineNr=0;
   while(!feof(input))
    {
     if(!fgets(LineBuffer, sizeof(LineBuffer), input)) break;
     lineNr++;

     if(LineBuffer[0]&&(LineBuffer[0]!=13)) // if no empty (or blank) line
      {
       if(LineBuffer[0]!=':')
        {
         _cprintf("Error in Intel HEX-record at line:%d, ':' expected!\n", lineNr);
         _cprintf("Line reads:%.40s...\n", LineBuffer);
         break;
        }
       else
        {
         error=0;
         byteHRecChecksum=0;
         byteCnt=hex2bin(&LineBuffer[1], 2);
         address=hex2bin(&LineBuffer[3], 4);

         //if(error) goto illegalRecord; // does not work (error is local on stack)! (must have been global before?)

         j=9;

         switch(hex2bin(&LineBuffer[7], 2))
          {
           case 00:
             if(((unsigned long)address>=MAX_MEMORY)||(address+byteCnt>MAX_MEMORY)) error=-1;
             break;
           case 01:
             /*if(startAddress!=-1)
              {
               _cprintf("startAddress twice at:%d!\n", lineNr);
               continue;
              }

             startAddress=address;*/

             if(!byteCnt) goto checkLastRecord;
           default:
//illegalRecord:
             _cprintf("Illegal HEX-record type at line:%d!\n", lineNr);
             continue;    // next line
          }

         if((unsigned)byteCnt>64)
          {
           if(byteCnt>255) _cprintf("Illegal character in size byte at line:%d!\n", lineNr);
           else            _cprintf("Size byte too big (exceeds 64) at line:%d!\n", lineNr);
           //break;
           goto error_CloseFile;
          }

         if(error)
          {
           _cprintf("Error in address field at line:%d!\n", lineNr);
           //break;
error_CloseFile:
           fclose(input);
error_noClose:
           _cprintf("Press any key to exit!\n");
           i=40;
           while(i--&&!_kbhit()) Sleep(100); // Delay console closing when launched from desktop
           while(_kbhit()) _getch();         // Read additional keys (two bytes must be read for certain keys)
           return;
          }


      ////////////// Read bytes ///////////////
         for(i=0; i<byteCnt; i++)
          {
           if(j>(sizeof(LineBuffer)-2)) break;
           if((temp=hex2bin(&LineBuffer[j], 2))<0) error|=4;

           if(BufferSrc[address+i]>=0) error|=1;
           BufferSrc[address+i]=temp;
           j+=2;
          }

      //////////// Test for errors ////////////

         if(error) // what was error OR 2 ? (see PC1715 loader or IHX to binary converter)
          {
           if((unsigned)error<3)
             _cprintf("Error %d duplicate HEX-record address:%04x line: %d\n", error, address, lineNr);
           else
            {
             _cprintf("Error in HEX-byte at line:%d!\n", lineNr);
            // break;
             goto error_CloseFile;
            }
          }


///////////// Checksum ////////////////////
         if(j>(sizeof(LineBuffer)-2))
          {
           _cprintf("Buffer overflow / HEX-record too long reading checksum field at line:%d!\n", lineNr);
           //break;
           goto error_CloseFile;
          }
         else
          {
checkLastRecord:
           if((temp=hex2bin(&LineBuffer[j], 2))<0)
            {
             _cprintf("Checksum illegal character at line:%d!\n", lineNr);
             //break;
             goto error_CloseFile;
            }
           else
            {
             if(byteHRecChecksum)
              {
               _cprintf("Wrong checksum at line:%d!\n", lineNr);
               //break;
               goto error_CloseFile;
              }
            }
          }
        }
      }
    } // while (!EOF)

   fclose(input);

   _cprintf("%d lines read!\n", lineNr);





//////////////////////////////////////////////////////////////////////////

// COM port (open and setup)

//////////////////////////////////////////////////////////////////////////

//   _getch(); // debugging

   if((hPort =
      CreateFile( comInterface /*"COM1:"/*szPort*/, GENERIC_READ | GENERIC_WRITE,
                  0,                    // exclusive access
                  NULL,                 // no security attrs
                  OPEN_EXISTING,
                  FILE_ATTRIBUTE_NORMAL /*| FILE_FLAG_OVERLAPPED*/, // overlapped I/O
                  NULL )) == (HANDLE) -1 )
    {
     _cprintf("COM open "); // "error..."
     goto errorWait;
    }

// setup device buffers
   SetupComm( hPort, 4096, 4096 ) ;

// purge any information in the buffer
   PurgeComm( hPort, PURGE_TXABORT | PURGE_RXABORT | PURGE_TXCLEAR | PURGE_RXCLEAR ) ;

// set up for non-overlapped I/O

   SetCommTimeouts( hPort, &comTimeout); //CommTimeOuts ) ;
   wsprintf(LineBuffer, "%s9600,o,8,1", comInterface); // >> RTS/DTR_CONTROL_ENABLE // RTS and DTR statically high
   if(!BuildCommDCB(LineBuffer/*"COM1:9600,o,8,2"*/ , &DeviceCon))  // Xon Xoff hardware flow control disabled
     goto closeOnErrorSetComm;

   DeviceCon.fBinary=1;
   DeviceCon.EvtChar=ETX;
   if(!SetCommState(hPort, &DeviceCon))
    {
closeOnErrorSetComm:
     _cprintf("SetCommParam ");
     goto errorCloseCOM;
    }

//  EscapeCommFunction(hPort, SETDTR);      // already done while opening or through SetCommState ?
   _cprintf("\rSend file %s to %s ...",  argv[2], comInterface); // comInterface -> &argv[1]
   Sleep(100);
   EscapeCommFunction(hPort, CLRDTR);
   Sleep(200); //100);   100ms was too short

   _cprintf("Connecting");
   i=3; // 1 second
   do
    {
     _cprintf(".");
     if(writeCmd(cmdTimeoutOff, sizeof(cmdTimeoutOff))==sizeof(cmdTimeoutOff)) goto nextCmd;
    }while(--i);

errorCloseCOM:
   CloseHandle(hPort);
errorWait:
   //comResult=GetLastError();
   _cprintf("error\n"); //press any key to resume or close!\n");_getch(); while (!_kbhit());
   goto error_noClose;  //return;

nextCmd:
   _cprintf(".done\n"); // connection
   if(!writeCmd(cmdFill0,sizeof(cmdFill0))) goto errorCloseCOM;


// *****************************************************

//  M   M   A   III N   N        L     OOO   OOO  PPPP
//  MM MM  A A   I  NN  N        L    O   O O   O P   P
//  M M M A   A  I  N N N  xxxx  L    O   O O   O PPPP
//  M   M AAAAA  I  N  NN        L    O   O O   O P
//  M   M A   A III N   N        LLLL  OOO   OOO  P

// *****************************************************


///////////////////// Write blocks of records ///////////////////////////

   i=0;
   while(i<= RAM_END)
    {
     if((unsigned)BufferSrc[i]<256)   // 1st byte of hex sequence found ?
      {
       char * dst=&LineBuffer[4];

       j=i;
       *(long*)LineBuffer=SOH|0x3000|(long)(i+offs)<<16; // SOH '0' adr.l adr.h
    // LineBuffer[1] = adr<0x20000? (adr<0x10000? CMD_WBLK0:CMD_WBLK1):CMD_WBLK32;
       do
        {
         unsigned tmp=BufferSrc[j++];

         if(tmp>256) {j--; break;}

         *dst=tmp;
         dst++;
         if((j-i)>=64) break;
        }
       while(j <= RAM_END);             // determine number of bytes

       *dst++=(temp=crc16((unsigned char*)LineBuffer, j-i+4))>>8;
       *dst=temp;
       if(!sendBlock(LineBuffer, j-i+6)) goto errorCloseCOM;

//////////////////////////// User break /////////////////////////////////
       if(_kbhit())
        {
         while(_kbhit()) if(_getch()==27)    // ESC
          {
           _cprintf("Download aborted!\n");
           goto finish;
          }
         else _cprintf("\007");              // Bell (output sound, handle ^C on error)
         _cprintf("\rPress ESC to abort!\n");
        }
//////////////////////////////////////////////////////////////////////////

       i=j;
      }
     else  i++;
    }
////////////////////////// End of main loop //////////////////////////////


   if(!writeCmd(cmdPowerDown,sizeof(cmdPowerDown))) goto errorCloseCOM;

finish:
   CloseHandle(hPort);
  } // file was successfully opened (and is already closed)
 _cprintf("done!\n");
}

