package mpu9250

// Approach adapted from the InvenSense DMP 6.1 drivers
// Also referenced https://github.com/brianc118/MPU9250/blob/master/MPU9250.cpp

import (
	"errors"
	"fmt"
	"log"
	"math"
	"sync"
	"time"

	"github.com/kidoman/embd"
	_ "github.com/kidoman/embd/host/all" // Empty import needed to initialize embd library.
	_ "github.com/kidoman/embd/host/rpi" // Empty import needed to initialize embd library.
)

const (
	bufSize  = 250            // Size of buffer storing instantaneous sensor values
	scaleMag = 4912.0 / 32760 // uT per count in 16-bit mode (0.15)

	ak16BitOutput = 0x10 // AK8963 CNTL1: 16-bit output
	akFuseROM     = 0x0F // AK8963 CNTL1: factory values can be read
	akSoftReset   = 0x01 // AK8963 CNTL2: reset the magnetometer
	akOverflow    = 0x08 // AK8963 ST2, HOFL: the field is too strong to measure

	// Read 9 bytes, INFO through ST2. The magnetometer sends the low byte first, so swap each pair,
	// with pairs starting at an odd address (HXL is 0x03).
	magReadCtrl = BIT_SLAVE_EN | 0x40 | 0x10 | 9
)

// MPUData contains all the values measured by an MPU9250.
// The magnetometer values are in uT and use the accelerometer's axes. The factory sensitivity values have
// been applied, but no hard or soft iron correction: whoever uses the values must do that.
type MPUData struct {
	G1, G2, G3        float64
	A1, A2, A3        float64
	M1, M2, M3        float64
	Temp              float64
	GAError, MagError error
	N, NM             int
	T, TM             time.Time
	DT, DTM           time.Duration
}

/*
MPU9250 represents an InvenSense MPU9250 9DoF chip.
All communication is via channels.
*/
type MPU9250 struct {
	i2cbus                embd.I2CBus
	scaleGyro, scaleAccel float64 // Max sensor reading for value 2**15-1
	sampleRate            int
	enableMag             bool
	magErr                error // Why the magnetometer isn't running; nil if it is
	muFactory             sync.Mutex
	magFactory            [3]byte         // Factory sensitivity values, magnetometer axes X, Y, Z
	C                     <-chan *MPUData // Current instantaneous sensor values
	CAvg                  <-chan *MPUData // Average sensor values (since CAvg last read)
	CBuf                  <-chan *MPUData // Buffer of instantaneous sensor values
	cC, cAvg, cBuf        chan *MPUData
	cMagRestart           chan chan error // Requests to set up the magnetometer again
	cClose                chan struct{}   // Closed to stop polling
	cDone                 chan struct{}   // Closed when polling has stopped
	closeOnce             sync.Once
}

/*
NewMPU9250 creates a new MPU9250 object according to the supplied parameters.  If there is no MPU9250 available or there
is an error creating the object, an error is returned.

A magnetometer that doesn't start is not an error here, because the gyro and accelerometer are still useful. It is
reported in MagError with every reading, and RestartMag tries again.

applyHWOffsets is ignored. The chip applies its own gyro and accelerometer offset registers before we read the data.
*/
func NewMPU9250(i2cbus *embd.I2CBus, sensitivityGyro, sensitivityAccel, sampleRate int, enableMag bool, applyHWOffsets bool) (*MPU9250, error) {
	var mpu = new(MPU9250)
	mpu.sampleRate = sampleRate
	mpu.enableMag = enableMag

	mpu.i2cbus = *i2cbus

	// Initialization of MPU
	// Reset device.
	if err := mpu.i2cWrite(MPUREG_PWR_MGMT_1, BIT_H_RESET); err != nil {
		return nil, errors.New("Error resetting MPU9250")
	}

	// Note: the following is in inv_mpu.c, but doesn't appear to be necessary from the MPU-9250 register map.
	// Wake up chip.
	time.Sleep(100 * time.Millisecond)
	if err := mpu.i2cWrite(MPUREG_PWR_MGMT_1, 0x00); err != nil {
		return nil, errors.New("Error waking MPU9250")
	}

	// Note: inv_mpu.c sets some registers here to allocate 1kB to the FIFO buffer and 3kB to the DMP.
	// It doesn't seem to be supported in the 1.6 version of the register map and we're not using FIFO anyway,
	// so we skip this.
	// Don't let FIFO overwrite DMP data
	if err := mpu.i2cWrite(MPUREG_ACCEL_CONFIG_2, BIT_FIFO_SIZE_1024|0x8); err != nil {
		return nil, errors.New("Error setting up MPU9250")
	}

	// Set Gyro and Accel sensitivities
	if err := mpu.SetGyroSensitivity(sensitivityGyro); err != nil {
		log.Println(err)
	}

	if err := mpu.SetAccelSensitivity(sensitivityAccel); err != nil {
		log.Println(err)
	}

	sampRate := byte(1000/mpu.sampleRate - 1)
	// The filters take a frequency in Hz, not the rate divider.
	halfRate := byte(math.Min(float64(mpu.sampleRate)/2, 255))
	// Default: Set Gyro LPF to half of sample rate
	if err := mpu.SetGyroLPF(halfRate); err != nil {
		return nil, err
	}

	// Default: Set Accel LPF to half of sample rate
	if err := mpu.SetAccelLPF(halfRate); err != nil {
		return nil, err
	}

	// Set sample rate to chosen
	if err := mpu.SetSampleRate(sampRate); err != nil {
		return nil, err
	}

	// Turn off FIFO buffer
	if err := mpu.i2cWrite(MPUREG_FIFO_EN, 0x00); err != nil {
		return nil, errors.New("MPU9250 Error: couldn't disable FIFO")
	}

	// Turn off interrupts
	if err := mpu.i2cWrite(MPUREG_INT_ENABLE, 0x00); err != nil {
		return nil, errors.New("MPU9250 Error: couldn't disable interrupts")
	}

	// Set clock source to PLL
	if err := mpu.i2cWrite(MPUREG_PWR_MGMT_1, INV_CLK_PLL); err != nil {
		return nil, errors.New("Error setting up MPU9250")
	}
	// Turn off all sensors -- Not sure if necessary, but it's in the InvenSense DMP driver
	if err := mpu.i2cWrite(MPUREG_PWR_MGMT_2, 0x63); err != nil {
		return nil, errors.New("Error setting up MPU9250")
	}
	time.Sleep(100 * time.Millisecond)
	// Turn on all gyro, all accel
	if err := mpu.i2cWrite(MPUREG_PWR_MGMT_2, 0x00); err != nil {
		return nil, errors.New("Error setting up MPU9250")
	}

	// Usually we don't want the automatic gyro bias compensation - it pollutes the gyro in a non-inertial frame.
	if err := mpu.EnableGyroBiasCal(false); err != nil {
		return nil, err
	}

	// Set up magnetometer
	if mpu.enableMag {
		if mpu.magErr = mpu.setupMag(); mpu.magErr != nil {
			log.Println(mpu.magErr)
		}
	}

	mpu.cC = make(chan *MPUData)
	mpu.cAvg = make(chan *MPUData)
	mpu.cBuf = make(chan *MPUData, bufSize)
	mpu.C, mpu.CAvg, mpu.CBuf = mpu.cC, mpu.cAvg, mpu.cBuf
	mpu.cMagRestart = make(chan chan error)
	mpu.cClose = make(chan struct{})
	mpu.cDone = make(chan struct{})

	go mpu.readSensors()

	// Give the IMU time to fully initialize and then clear out any bad values from the averages.
	time.Sleep(500 * time.Millisecond) // Make sure it's ready
	<-mpu.CAvg                         // Discard the first readings.

	return mpu, nil
}

// setupMag resets the magnetometer, checks that it answers, and tells the MPU9250 to read it at every sample.
// The magnetometer (AK8963) is a separate chip on the MPU9250's own I2C bus.
func (mpu *MPU9250) setupMag() error {
	fail := func(step string, err error) error {
		return fmt.Errorf("MPU9250 Error: magnetometer setup, %s: %v", step, err)
	}

	userCtrl, err := mpu.i2cRead(MPUREG_USER_CTRL)
	if err != nil {
		return fail("reading USER_CTRL", err)
	}

	// Bypass mode connects the magnetometer directly to our bus, so that we can talk to it ourselves.
	if err := mpu.i2cWrite(MPUREG_USER_CTRL, userCtrl&^BIT_AUX_IF_EN); err != nil {
		return fail("stopping the I2C master", err)
	}
	time.Sleep(3 * time.Millisecond)
	if err := mpu.i2cWrite(MPUREG_INT_PIN_CFG, BIT_BYPASS_EN); err != nil {
		return fail("bypass on", err)
	}
	time.Sleep(3 * time.Millisecond)

	// Resetting the MPU9250 doesn't reset the magnetometer, so do it here.
	id, magErr := mpu.i2cbus.ReadByteFromReg(AK8963_I2C_ADDR, AK8963_WIA)
	if magErr == nil && id != AK8963_Device_ID {
		magErr = fmt.Errorf("wrong ID %#x", id)
	}
	if magErr == nil {
		magErr = mpu.i2cbus.WriteByteToReg(AK8963_I2C_ADDR, AK8963_CNTL2, akSoftReset)
		time.Sleep(10 * time.Millisecond)
	}
	if magErr == nil {
		magErr = mpu.readMagFactory()
	}

	// Always leave bypass mode, even if the magnetometer didn't answer.
	if err := mpu.i2cWrite(MPUREG_INT_PIN_CFG, 0x00); err != nil {
		return fail("bypass off", err)
	}
	if magErr != nil {
		return fail("talking to the AK8963", magErr)
	}

	sampleDiv := byte(0)
	if mpu.sampleRate >= AK8963_MAX_SAMPLE_RATE {
		sampleDiv = byte(mpu.sampleRate/AK8963_MAX_SAMPLE_RATE - 1)
	}
	for _, w := range []struct {
		reg, value byte
		step       string
	}{
		{MPUREG_USER_CTRL, userCtrl | BIT_AUX_IF_EN, "starting the I2C master"},
		{MPUREG_I2C_MST_CTRL, 0x40, "I2C master settings"},
		// Slave 0 copies the magnetometer's registers into EXT_SENS_DATA.
		{MPUREG_I2C_SLV0_ADDR, BIT_I2C_READ | AK8963_I2C_ADDR, "slave 0 address"},
		{MPUREG_I2C_SLV0_REG, AK8963_INFO, "slave 0 register"},
		{MPUREG_I2C_SLV0_CTRL, magReadCtrl, "slave 0 control"},
		// Slave 1 then starts the next measurement.
		{MPUREG_I2C_SLV1_ADDR, AK8963_I2C_ADDR, "slave 1 address"},
		{MPUREG_I2C_SLV1_REG, AK8963_CNTL1, "slave 1 register"},
		{MPUREG_I2C_SLV1_DO, AKM_SINGLE_MEASUREMENT | ak16BitOutput, "slave 1 data"},
		{MPUREG_I2C_SLV1_CTRL, BIT_SLAVE_EN | 1, "slave 1 control"},
		// At high sample rates, don't use the slaves at every sample. The divider is in SLV4_CTRL.
		{MPUREG_I2C_MST_DELAY_CTRL, 0x03, "slave delay"},
		{MPUREG_I2C_SLV4_CTRL, sampleDiv, "slave rate"},
	} {
		if err := mpu.i2cWrite(w.reg, w.value); err != nil {
			return fail(w.step, err)
		}
	}
	return nil
}

// readMagFactory reads the sensitivity of each magnetometer axis, which was measured at the factory.
// Without it the readings would be more than 10% wrong, so a failure counts as a failed setup.
// Bypass mode must be on.
func (mpu *MPU9250) readMagFactory() error {
	var asa [3]byte
	err := mpu.i2cbus.WriteByteToReg(AK8963_I2C_ADDR, AK8963_CNTL1, akFuseROM)
	time.Sleep(time.Millisecond)
	if err == nil {
		err = mpu.i2cbus.ReadFromReg(AK8963_I2C_ADDR, AK8963_ASAX, asa[:])
	}
	if err2 := mpu.i2cbus.WriteByteToReg(AK8963_I2C_ADDR, AK8963_CNTL1, AKM_POWER_DOWN); err == nil {
		err = err2
	}
	time.Sleep(time.Millisecond)
	if err != nil {
		return fmt.Errorf("reading factory values: %v", err)
	}
	for _, v := range asa {
		if v == 0x00 || v == 0xFF { // what a chip that doesn't answer properly gives
			return fmt.Errorf("bad factory values % X", asa[:])
		}
	}
	mpu.muFactory.Lock()
	mpu.magFactory = asa
	mpu.muFactory.Unlock()
	log.Printf("MPU9250 Info: magnetometer factory values X, Y, Z: % X\n", asa[:])
	return nil
}

// MagFactory returns the magnetometer's factory sensitivity values for its own X, Y and Z axes, as stored in
// the chip. They differ from chip to chip, so they also show whether the IMU has been replaced.
// They are zero if the magnetometer has never started.
func (mpu *MPU9250) MagFactory() [3]byte {
	mpu.muFactory.Lock()
	defer mpu.muFactory.Unlock()
	return mpu.magFactory
}

// MagFactoryGain converts a factory sensitivity value to a gain, with the formula from the AK8963 datasheet.
func MagFactoryGain(asa byte) float64 { return (float64(asa)-128)/256 + 1 }

// RestartMag sets up the magnetometer again. The gyro and accelerometer keep their settings and pause for
// less than 0.1 seconds.
func (mpu *MPU9250) RestartMag() error {
	if !mpu.enableMag {
		return errors.New("MPU9250 Error: magnetometer is not enabled")
	}
	result := make(chan error, 1)
	select {
	case mpu.cMagRestart <- result:
		return <-result
	case <-mpu.cDone:
		return errors.New("MPU9250 Error: driver is closed")
	}
}

// readGyroAccel reads all gyro, accelerometer and temperature registers at once, so they are from the same sample.
func (mpu *MPU9250) readGyroAccel() (g, a [3]int16, tmp int16, err error) {
	var b [14]byte // accel X Y Z, temperature, gyro X Y Z; high byte first
	if err = mpu.i2cbus.ReadFromReg(MPU_ADDRESS, MPUREG_ACCEL_XOUT_H, b[:]); err != nil {
		err = fmt.Errorf("MPU9250 Error: couldn't read gyro/accel: %v", err)
		return
	}
	for i := range a {
		a[i] = word(b[2*i:])
		g[i] = word(b[8+2*i:])
	}
	tmp = word(b[6:])
	return
}

// readMag reads the magnetometer values that the MPU9250 has collected, in the magnetometer's own axes.
func (mpu *MPU9250) readMag() (m [3]int16, err error) {
	// After the byte swap: ST1, INFO, XH, XL, YH, YL, ZH, ZL, ST2.
	var b [9]byte
	if err = mpu.i2cbus.ReadFromReg(MPU_ADDRESS, MPUREG_EXT_SENS_DATA_00, b[:]); err != nil {
		err = fmt.Errorf("MPU9250 Error: couldn't read magnetometer: %v", err)
		return
	}
	if b[0]&AKM_DATA_READY == 0 {
		return m, errors.New("MPU9250 Error: magnetometer data not ready")
	}
	if b[8]&akOverflow != 0 {
		return m, errors.New("MPU9250 Error: magnetic field too strong")
	}
	for i := range m {
		m[i] = word(b[2+2*i:])
	}
	return
}

func word(b []byte) int16 { return int16(uint16(b[0])<<8 | uint16(b[1])) }

// alignMag converts counts to uT with the factory values, and turns the magnetometer's axes to match the
// accelerometer's. In this chip, the magnetometer's X and Y are swapped and its Z points the other way.
func alignMag(x, y, z float64, asa [3]byte) (m1, m2, m3 float64) {
	return y * scaleMag * MagFactoryGain(asa[1]),
		x * scaleMag * MagFactoryGain(asa[0]),
		-z * scaleMag * MagFactoryGain(asa[2])
}

// readSensors polls the gyro, accelerometer and magnetometer sensors as well as the die temperature.
// Communication is via channels. Everything that talks to the chip after startup runs here.
func (mpu *MPU9250) readSensors() {
	var (
		g, a, m       [3]int16 // Current values
		tmp           int16
		avg, ava, avm [3]float64 // Totals since the averages were last read
		avtmp         float64
		n, nm         float64 // Number of readings in the totals
		gaError       error
		magError      = mpu.magErr
		t, tm         time.Time
		t0, t0m       = time.Now(), time.Now()
		curdata       = &MPUData{GAError: errors.New("MPU9250 Error: no data yet")}
	)

	defer close(mpu.cDone)
	defer close(mpu.cC)
	defer close(mpu.cAvg)
	defer close(mpu.cBuf)

	magSampleRate := mpu.sampleRate
	if magSampleRate > AK8963_MAX_SAMPLE_RATE {
		magSampleRate = AK8963_MAX_SAMPLE_RATE
	}

	//TODO westphae: use the clock to record actual time instead of a timer
	clock := time.NewTicker(time.Duration(int(1000.0/float32(mpu.sampleRate)+0.5)) * time.Millisecond)
	defer clock.Stop()
	clockMag := time.NewTicker(time.Duration(int(1000.0/float32(magSampleRate)+0.5)) * time.Millisecond)
	defer clockMag.Stop()

	makeMPUData := func() *MPUData {
		d := MPUData{
			G1:      float64(g[0]) * mpu.scaleGyro,
			G2:      float64(g[1]) * mpu.scaleGyro,
			G3:      float64(g[2]) * mpu.scaleGyro,
			A1:      float64(a[0]) * mpu.scaleAccel,
			A2:      float64(a[1]) * mpu.scaleAccel,
			A3:      float64(a[2]) * mpu.scaleAccel,
			Temp:    float64(tmp)/340 + 36.53,
			GAError: gaError, MagError: magError,
			N: 1, NM: 1,
			T: t, TM: tm,
		}
		d.M1, d.M2, d.M3 = alignMag(float64(m[0]), float64(m[1]), float64(m[2]), mpu.MagFactory())
		if gaError != nil {
			d.N = 0
		}
		if magError != nil {
			d.NM = 0
		}
		return &d
	}

	// The averages cover the time since they were last read. n and nm are 0 if there has been no good
	// reading in that time.
	makeAvgMPUData := func() *MPUData {
		d := MPUData{}
		if n > 0 {
			d.G1 = avg[0] / n * mpu.scaleGyro
			d.G2 = avg[1] / n * mpu.scaleGyro
			d.G3 = avg[2] / n * mpu.scaleGyro
			d.A1 = ava[0] / n * mpu.scaleAccel
			d.A2 = ava[1] / n * mpu.scaleAccel
			d.A3 = ava[2] / n * mpu.scaleAccel
			d.Temp = (avtmp/n)/340 + 36.53
			d.N = int(n + 0.5)
			d.T = t
			d.DT = t.Sub(t0)
		} else if d.GAError = gaError; d.GAError == nil {
			d.GAError = errors.New("MPU9250 Error: No new accel/gyro values")
		}
		if nm > 0 {
			d.M1, d.M2, d.M3 = alignMag(avm[0]/nm, avm[1]/nm, avm[2]/nm, mpu.MagFactory())
			d.NM = int(nm + 0.5)
			d.TM = tm
			d.DTM = tm.Sub(t0m)
		} else if d.MagError = magError; d.MagError == nil {
			d.MagError = errors.New("MPU9250 Error: No new magnetometer values")
		}
		return &d
	}

	for {
		select {
		case t = <-clock.C: // Read accel/gyro data:
			var g1, a1 [3]int16
			var tmp1 int16
			if g1, a1, tmp1, gaError = mpu.readGyroAccel(); gaError == nil {
				g, a, tmp = g1, a1, tmp1
				for i := range g {
					avg[i] += float64(g[i])
					ava[i] += float64(a[i])
				}
				avtmp += float64(tmp)
				n++
			}
			curdata = makeMPUData()
			select {
			case mpu.cBuf <- curdata: // We update the buffer every time we read a new value.
			default: // If buffer is full, remove oldest value and put in newest.
				select {
				case <-mpu.cBuf:
				default:
				}
				mpu.cBuf <- curdata
			}
		case now := <-clockMag.C: // Read magnetometer data:
			if !mpu.enableMag || mpu.magErr != nil {
				continue
			}
			var m1 [3]int16
			if m1, magError = mpu.readMag(); magError == nil {
				m, tm = m1, now
				for i := range m {
					avm[i] += float64(m[i])
				}
				nm++
			}
		case result := <-mpu.cMagRestart:
			mpu.magErr = mpu.setupMag()
			magError = mpu.magErr
			avm, nm = [3]float64{}, 0
			result <- mpu.magErr
		case mpu.cC <- curdata: // Send the latest values
		case mpu.cAvg <- makeAvgMPUData(): // Send the averages, then start new ones
			avg, ava, avm = [3]float64{}, [3]float64{}, [3]float64{}
			avtmp = 0
			n, nm = 0, 0
			t0, t0m = t, tm
		case <-mpu.cClose:
			return // "break" would only leave the select, and polling would go on
		}
	}
}

// CloseMPU stops the driver from reading the MPU, and waits until it has stopped.
// To start again, call NewMPU9250.
func (mpu *MPU9250) CloseMPU() {
	mpu.closeOnce.Do(func() { close(mpu.cClose) })
	<-mpu.cDone
}

// SetSampleRate changes the sampling rate of the MPU.
func (mpu *MPU9250) SetSampleRate(rate byte) (err error) {
	errWrite := mpu.i2cWrite(MPUREG_SMPLRT_DIV, byte(rate)) // Set sample rate to chosen
	if errWrite != nil {
		err = fmt.Errorf("MPU9250 Error: Couldn't set sample rate: %s", errWrite.Error())
	}
	return
}

// SetGyroLPF sets the low pass filter for the gyro.
func (mpu *MPU9250) SetGyroLPF(rate byte) (err error) {
	var r byte
	switch {
	case rate >= 188:
		r = BITS_DLPF_CFG_188HZ
	case rate >= 98:
		r = BITS_DLPF_CFG_98HZ
	case rate >= 42:
		r = BITS_DLPF_CFG_42HZ
	case rate >= 20:
		r = BITS_DLPF_CFG_20HZ
	case rate >= 10:
		r = BITS_DLPF_CFG_10HZ
	default:
		r = BITS_DLPF_CFG_5HZ
	}

	errWrite := mpu.i2cWrite(MPUREG_CONFIG, r)
	if errWrite != nil {
		err = fmt.Errorf("MPU9250 Error: couldn't set Gyro LPF: %s", errWrite.Error())
	}
	return
}

// SetAccelLPF sets the low pass filter for the accelerometer.
func (mpu *MPU9250) SetAccelLPF(rate byte) (err error) {
	var r byte
	switch {
	case rate >= 218:
		r = BITS_DLPF_CFG_188HZ
	case rate >= 99:
		r = BITS_DLPF_CFG_98HZ
	case rate >= 45:
		r = BITS_DLPF_CFG_42HZ
	case rate >= 21:
		r = BITS_DLPF_CFG_20HZ
	case rate >= 10:
		r = BITS_DLPF_CFG_10HZ
	default:
		r = BITS_DLPF_CFG_5HZ
	}

	errWrite := mpu.i2cWrite(MPUREG_ACCEL_CONFIG_2, r)
	if errWrite != nil {
		err = fmt.Errorf("MPU9250 Error: couldn't set Accel LPF: %s", errWrite.Error())
	}
	return
}

// EnableGyroBiasCal enables or disables motion bias compensation for the gyro.
// For flying we generally do not want this!
func (mpu *MPU9250) EnableGyroBiasCal(enable bool) error {
	enableRegs := []byte{0xb8, 0xaa, 0xb3, 0x8d, 0xb4, 0x98, 0x0d, 0x35, 0x5d}
	disableRegs := []byte{0xb8, 0xaa, 0xaa, 0xaa, 0xb0, 0x88, 0xc3, 0xc5, 0xc7}

	if enable {
		if err := mpu.memWrite(CFG_MOTION_BIAS, &enableRegs); err != nil {
			return errors.New("Unable to enable motion bias compensation")
		}
	} else {
		if err := mpu.memWrite(CFG_MOTION_BIAS, &disableRegs); err != nil {
			return errors.New("Unable to disable motion bias compensation")
		}
	}

	return nil
}

// SampleRate returns the current sample rate of the MPU9250, in Hz.
func (mpu *MPU9250) SampleRate() int {
	return mpu.sampleRate
}

// MagEnabled returns whether or not the magnetometer is being read.
func (mpu *MPU9250) MagEnabled() bool {
	return mpu.enableMag
}

// SetGyroSensitivity sets the gyro sensitivity of the MPU9250; it must be one of the following values:
// 250, 500, 1000, 2000 (all in deg/s).
func (mpu *MPU9250) SetGyroSensitivity(sensitivityGyro int) (err error) {
	var sensGyro byte

	switch sensitivityGyro {
	case 2000:
		sensGyro = BITS_FS_2000DPS
		mpu.scaleGyro = 2000.0 / float64(math.MaxInt16)
	case 1000:
		sensGyro = BITS_FS_1000DPS
		mpu.scaleGyro = 1000.0 / float64(math.MaxInt16)
	case 500:
		sensGyro = BITS_FS_500DPS
		mpu.scaleGyro = 500.0 / float64(math.MaxInt16)
	case 250:
		sensGyro = BITS_FS_250DPS
		mpu.scaleGyro = 250.0 / float64(math.MaxInt16)
	default:
		err = fmt.Errorf("MPU9250 Error: %d is not a valid gyro sensitivity", sensitivityGyro)
	}

	if errWrite := mpu.i2cWrite(MPUREG_GYRO_CONFIG, sensGyro); errWrite != nil {
		err = errors.New("MPU9250 Error: couldn't set gyro sensitivity")
	}

	return
}

// SetAccelSensitivity sets the accelerometer sensitivity of the MPU9250; it must be one of the following values:
// 2, 4, 8, 16, all in G (gravity).
func (mpu *MPU9250) SetAccelSensitivity(sensitivityAccel int) (err error) {
	var sensAccel byte

	switch sensitivityAccel {
	case 16:
		sensAccel = BITS_FS_16G
		mpu.scaleAccel = 16.0 / float64(math.MaxInt16)
	case 8:
		sensAccel = BITS_FS_8G
		mpu.scaleAccel = 8.0 / float64(math.MaxInt16)
	case 4:
		sensAccel = BITS_FS_4G
		mpu.scaleAccel = 4.0 / float64(math.MaxInt16)
	case 2:
		sensAccel = BITS_FS_2G
		mpu.scaleAccel = 2.0 / float64(math.MaxInt16)
	default:
		err = fmt.Errorf("MPU9250 Error: %d is not a valid accel sensitivity", sensitivityAccel)
	}

	if errWrite := mpu.i2cWrite(MPUREG_ACCEL_CONFIG, sensAccel); errWrite != nil {
		err = errors.New("MPU9250 Error: couldn't set accel sensitivity")
	}

	return
}

func (mpu *MPU9250) i2cWrite(register, value byte) (err error) {

	if errWrite := mpu.i2cbus.WriteByteToReg(MPU_ADDRESS, register, value); errWrite != nil {
		err = fmt.Errorf("MPU9250 Error writing %X to %X: %s\n",
			value, register, errWrite.Error())
	} else {
		time.Sleep(time.Millisecond)
	}
	return
}

func (mpu *MPU9250) i2cRead(register byte) (value uint8, err error) {
	value, errWrite := mpu.i2cbus.ReadByteFromReg(MPU_ADDRESS, register)
	if errWrite != nil {
		err = fmt.Errorf("i2cRead error: %s", errWrite.Error())
	}
	return
}

func (mpu *MPU9250) memWrite(addr uint16, data *[]byte) error {
	var err error
	var tmp = make([]byte, 2)

	tmp[0] = byte(addr >> 8)
	tmp[1] = byte(addr & 0xFF)

	// Check memory bank boundaries
	if tmp[1]+byte(len(*data)) > MPU_BANK_SIZE {
		return errors.New("Bad address: writing outside of memory bank boundaries")
	}

	err = mpu.i2cbus.WriteToReg(MPU_ADDRESS, MPUREG_BANK_SEL, tmp)
	if err != nil {
		return fmt.Errorf("MPU9250 Error selecting memory bank: %s\n", err.Error())
	}

	err = mpu.i2cbus.WriteToReg(MPU_ADDRESS, MPUREG_MEM_R_W, *data)
	if err != nil {
		return fmt.Errorf("MPU9250 Error writing to the memory bank: %s\n", err.Error())
	}

	return nil
}
