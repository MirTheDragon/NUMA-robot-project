#ifndef _PCA9685_H
#define _PCA9685_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// debug and test flags
extern bool _PCA9685_DEBUG;
extern bool _PCA9685_TEST;

// mode registers for direct access
extern unsigned char _PCA9685_MODE1;
extern unsigned char _PCA9685_MODE2;



// number of channels
#define _PCA9685_CHANS		16

// position and length of usable registers (for dumping to stdout)
#define _PCA9685_FIRSTLOREG	0x00
#define _PCA9685_LOREGS		70
#define _PCA9685_FIRSTHIREG	0xFA
#define _PCA9685_HIREGS		5

// register addresses
#define _PCA9685_MODE1REG	0x00
#define _PCA9685_MODE2REG	0x01
#define _PCA9685_BASEPWMREG	0x06
#define _PCA9685_ALLLEDREG	0xFA
#define _PCA9685_PRESCALEREG	0xFE

// bit positions within MODE1 register
#define _PCA9685_ALLCALLBIT	0x01
#define _PCA9685_SUB3BIT	0x02
#define _PCA9685_SUB2BIT	0x04
#define _PCA9685_SUB1BIT	0x08
#define _PCA9685_SLEEPBIT	0x10
#define _PCA9685_AUTOINCBIT	0x20
#define _PCA9685_EXTCLKBIT	0x40
#define _PCA9685_RESTARTBIT	0x80

// bit positions within MODE2 register
#define _PCA9685_OUTNE0BIT	0x01
#define _PCA9685_OUTNE1BIT	0x02
#define _PCA9685_OUTDRVBIT	0x04
#define _PCA9685_OCHBIT 	0x08
#define _PCA9685_INVRTBIT	0x10

// control register value to initiate device reset
#define _PCA9685_RESETVAL	0x06
// control register address for i2c all call
#define _PCA9685_GENCALLADDR	0x00

// PWM frequency limits
#define _PCA9685_MAXFREQ	1526
#define _PCA9685_MINFREQ	24

// PWM value limits
#define _PCA9685_MINVAL		0x000
#define _PCA9685_MAXVAL		0xFFF


// open the I2C bus device and assign the default slave address
int PCA9685_openI2C(unsigned char adpt, unsigned char addr);

// initialize a pca device to defaults, turn off PWM's, and set the freq
int PCA9685_initPWM(int fd, unsigned char addr, unsigned int freq);

// is the device awake and does it take new vals? 1 = yes, 0 = no: noise changed its settings or it was
// reset, use PCA9685_recover, -1 = it does not answer
int PCA9685_isRunning(int fd, unsigned char addr);

// give one device its settings back. Its outputs stay on, unless it was reset. Other devices are not touched
int PCA9685_recover(int fd, unsigned char addr, unsigned int freq);

// set all PWM channels from two arrays of ON and OFF vals in one transaction
int PCA9685_setPWMVals(int fd, unsigned char addr,
                       unsigned int* onVals, unsigned int* offVals);

// the same for count channels, starting at channel first
int PCA9685_setPWMRange(int fd, unsigned char addr, int first, int count,
                        unsigned int* onVals, unsigned int* offVals);

// set a single PWM channel with a 16-bit ON val and a 16-bit OFF val
int PCA9685_setPWMVal(int fd, unsigned char addr, unsigned char reg,
                      unsigned int on, unsigned int off);

// set all PWM channels with one 16-bit ON val and one 16-bit OFF val
int PCA9685_setAllPWM(int fd, unsigned char addr,
                      unsigned int on, unsigned int off);

// get both register values in one transaction
int PCA9685_getRegVals(int fd, unsigned char addr,
                       unsigned char* mode1val, unsigned char* mode2val);

// get all PWM channels in two arrays of ON and OFF vals in one transaction
int PCA9685_getPWMVals(int fd, unsigned char addr,
                       unsigned int* onVals, unsigned int* offVals);

// get a single PWM channel 16-bit ON val and 16-bit OFF val
int PCA9685_getPWMVal(int fd, unsigned char addr, unsigned char reg,
                      unsigned int* on, unsigned int* off);

// print out the values of all registers used in a pca
int PCA9685_dumpAllRegs(int fd, unsigned char addr);



// set the PWM frequency
int _PCA9685_setPWMFreq(int fd, unsigned char addr, unsigned int freq);

// dump the contents of the LO registers (modes and PWM)
int _PCA9685_dumpLoRegs(unsigned char* buf);

// dump the contents of the last six registers
int _PCA9685_dumpHiRegs(unsigned char* buf);

// read I2C bytes from a register at an address
int _PCA9685_readI2CReg(int fd, unsigned char addr, unsigned char startReg,
            int len, unsigned char* readBuf);

// write I2C bytes to a register at an address
int _PCA9685_writeI2CReg(int fd, unsigned char addr, unsigned char startReg,
             int len, unsigned char* writeBuf);

// write I2C bytes to an address  
int _PCA9685_writeI2CRaw(int fd, unsigned char addr, int len,
                         unsigned char* writeBuf);

// wrapper for ioctl()
int _PCA9685_ioctl(int fd, unsigned long int request, char *argp);

// wrapper for open()
int _PCA9685_open(const char *pathname, int flags);


#ifdef __cplusplus
}
#endif

#endif  // _PCA9685_H