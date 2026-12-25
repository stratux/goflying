package icm20948

// The ICM-20948's magnetometer is an AK09916, a separate chip inside the same package, on the ICM-20948's own
// I2C bus. It is not the AK8963 of the MPU9250: its registers are in other places and it has no factory
// sensitivity values.

import (
	"errors"
	"fmt"
	"log"
	"time"
)

// ICM-20948 registers that the magnetometer needs. Some constants in dmp_constants.go still hold MPU9250
// addresses (INT_PIN_CFG, USER_CTRL and others), so these have their own names. All are in bank 0.
const (
	icmUserCtrl  = 0x03
	icmIntPinCfg = 0x0F
	icmI2CMstEn  = 0x20 // USER_CTRL: the chip's own I2C master (relay)
	icmBypassEn  = 0x02 // INT_PIN_CFG: connect the magnetometer to our bus
)

// AK09916 registers.
const (
	AK09916Addr     = 0x0C // fixed; the chip has no address pin
	AK09916WIA2     = 0x01 // device ID
	AK09916DeviceID = 0x09
	AK09916ST1      = 0x10 // bit 0: data ready
	AK09916HXL      = 0x11 // X, Y, Z follow, low byte first
	AK09916ST2      = 0x18 // must be read after the data; bit 3: overflow
	AK09916CNTL2    = 0x31 // mode
	AK09916CNTL3    = 0x32 // bit 0: soft reset

	akModeSingle    = 0x01 // one measurement, then back to power-down by itself
	akSoftReset     = 0x01
	akDataReady     = 0x01
	akOverflow      = 0x08
	ak09916MaxRate  = 100  // a single measurement takes up to 8.2 ms
	magReadLength   = 9    // ST1, X, Y, Z, TMPS (unused), ST2
	scaleMagAK09916 = 0.15 // uT per count
)

var errMagNotReady = errors.New("ICM20948: no new magnetometer data")

// setupMag connects the magnetometer to our I2C bus (bypass mode), checks that it answers, resets it and
// asks for the first measurement. It stays in bypass mode: readMag reads it directly at 0x0C.
//
// The AK09916 is used in single measurement mode: each readMag collects one measurement and asks for the
// next. On the first real ICM-20948 (Dec 21), continuous mode fell back to power-down by itself after 5 to
// 15 seconds, while single measurements worked every time. Asking at every read also means a magnetometer
// that resets itself is working again at the next read.
//
// The chip's own I2C master (relay) could read it for us instead. Bypass is simpler and was the one that
// worked on the first real ICM-20948 (Dec 21), and nothing else on Stratux's bus uses 0x0C.
func (mpu *ICM20948) setupMag() error {
	fail := func(step string, err error) error {
		return fmt.Errorf("ICM20948 Error: magnetometer setup, %s: %v", step, err)
	}

	if err := mpu.setRegBank(0); err != nil {
		return fail("register bank 0", err)
	}
	userCtrl, err := mpu.i2cRead(icmUserCtrl)
	if err != nil {
		return fail("reading USER_CTRL", err)
	}
	// The relay must be off in bypass mode.
	if err := mpu.i2cWrite(icmUserCtrl, userCtrl&^icmI2CMstEn); err != nil {
		return fail("stopping the I2C master", err)
	}
	time.Sleep(3 * time.Millisecond)
	if err := mpu.i2cWrite(icmIntPinCfg, icmBypassEn); err != nil {
		return fail("bypass on", err)
	}
	time.Sleep(3 * time.Millisecond)

	id, err := mpu.i2cbus.ReadByteFromReg(AK09916Addr, AK09916WIA2)
	if err == nil && id != AK09916DeviceID {
		err = fmt.Errorf("wrong ID %#x, expected %#x", id, AK09916DeviceID)
	}
	if err != nil {
		return fail("talking to the AK09916", err)
	}
	// Resetting the ICM-20948 doesn't reset the magnetometer.
	if err := mpu.i2cbus.WriteByteToReg(AK09916Addr, AK09916CNTL3, akSoftReset); err != nil {
		return fail("resetting the AK09916", err)
	}
	time.Sleep(10 * time.Millisecond)
	if err := mpu.i2cbus.WriteByteToReg(AK09916Addr, AK09916CNTL2, akModeSingle); err != nil {
		return fail("starting the AK09916", err)
	}
	time.Sleep(10 * time.Millisecond) // the first measurement

	mpu.muMag.Lock()
	mpu.magReady = true
	mpu.muMag.Unlock()
	log.Println("ICM20948 Info: magnetometer AK09916 started")
	return nil
}

// readMag reads the magnetometer directly, in its own axes: ST1, the three axes (low byte first), an unused
// byte and ST2. Reading through ST2 tells the magnetometer we are done with the data. Then it asks for the
// next measurement, which is ready long before the next read.
// It returns errMagNotReady if there is no new measurement.
func (mpu *ICM20948) readMag() (m [3]int16, err error) {
	var b [magReadLength]byte
	err = mpu.i2cbus.ReadFromReg(AK09916Addr, AK09916ST1, b[:])
	// Ask for the next one whatever happened: this also restarts a magnetometer that has reset itself.
	errNext := mpu.i2cbus.WriteByteToReg(AK09916Addr, AK09916CNTL2, akModeSingle)
	if err == nil && errNext != nil {
		err = errNext
	}
	if err != nil {
		return m, fmt.Errorf("ICM20948 Error: couldn't read magnetometer: %v", err)
	}
	if b[0]&akDataReady == 0 {
		return m, errMagNotReady
	}
	if b[8]&akOverflow != 0 {
		return m, errors.New("ICM20948 Error: magnetic field too strong")
	}
	for i := range m {
		m[i] = int16(uint16(b[1+2*i]) | uint16(b[2+2*i])<<8)
	}
	return m, nil
}

// alignMag converts counts to uT and turns the magnetometer's axes to match the accelerometer's.
// In this chip, the magnetometer's X matches, and its Y and Z point the other way.
func alignMag(x, y, z float64) (m1, m2, m3 float64) {
	return x * scaleMagAK09916, -y * scaleMagAK09916, -z * scaleMagAK09916
}

// MagReady reports whether the magnetometer has started at least once.
func (mpu *ICM20948) MagReady() bool {
	mpu.muMag.Lock()
	defer mpu.muMag.Unlock()
	return mpu.magReady
}

// RestartMag sets up the magnetometer again. The gyro and accelerometer keep their settings.
func (mpu *ICM20948) RestartMag() error {
	if !mpu.enableMag {
		return errors.New("ICM20948 Error: magnetometer is not enabled")
	}
	result := make(chan error, 1)
	select {
	case mpu.cMagRestart <- result:
		return <-result
	case <-mpu.cDone:
		return errors.New("ICM20948 Error: driver is closed")
	}
}
