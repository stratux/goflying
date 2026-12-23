package icm20948

// Approach adapted from the InvenSense DMP 6.1 drivers
// Also referenced https://github.com/brianc118/ICM20948/blob/master/ICM20948.cpp

import (
	"encoding/json"
	"errors"
	"fmt"
	"log"
	"math"
	"os"
	"sync"
	"time"

	"github.com/kidoman/embd"
	_ "github.com/kidoman/embd/host/all" // Empty import needed to initialize embd library.
	_ "github.com/kidoman/embd/host/rpi" // Empty import needed to initialize embd library.
)

const (
	bufSize         = 250 // Size of buffer storing instantaneous sensor values
	scaleMag        = 9830.0 / 65536
	calDataLocation = "/etc/icm20948cal.json"
)

// MPUData contains all the values measured by an ICM20948.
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

type mpuCalData struct {
	A01, A02, A03    float64 // Accelerometer hardware bias
	G01, G02, G03    float64 // Gyro hardware bias
	M01, M02, M03    float64 // Magnetometer hardware bias
	Ms11, Ms12, Ms13 float64 // Magnetometer rescaling matrix
	Ms21, Ms22, Ms23 float64 // (Only diagonal is used currently)
	Ms31, Ms32, Ms33 float64
}

func (d *mpuCalData) reset() {
	d.Ms11 = 1
	d.Ms22 = 1
	d.Ms33 = 1
}

func (d *mpuCalData) save() {
	fd, err := os.OpenFile(calDataLocation, os.O_CREATE|os.O_WRONLY|os.O_TRUNC, os.FileMode(0644))
	if err != nil {
		log.Printf("ICM20948: Error saving calibration data to %s: %s", calDataLocation, err.Error())
		return
	}
	defer fd.Close()
	calData, err := json.Marshal(d)
	if err != nil {
		log.Printf("ICM20948: Error marshaling calibration data: %s", err)
		return
	}
	fd.Write(calData)
}

func (d *mpuCalData) load() (err error) {
	//d.M01 = 1638.0
	//d.M02 = -589.0
	//d.M03 = -2153.0
	//d.Ms11 = 0.00031969309462915601
	//d.Ms22 = 0.00035149384885764499
	//d.Ms33 = 0.00028752156411730879
	//d.save()
	//return
	errstr := "ICM20948: Error reading calibration data from %s: %s"
	fd, rerr := os.Open(calDataLocation)
	if rerr != nil {
		err = fmt.Errorf(errstr, calDataLocation, rerr.Error())
		return
	}
	defer fd.Close()
	buf := make([]byte, 1024)
	count, rerr := fd.Read(buf)
	if rerr != nil {
		err = fmt.Errorf(errstr, calDataLocation, rerr.Error())
		return
	}
	rerr = json.Unmarshal(buf[0:count], d)
	if rerr != nil {
		err = fmt.Errorf(errstr, calDataLocation, rerr.Error())
		return
	}
	return
}

/*
ICM20948 represents an InvenSense ICM20948 9DoF chip.
All communication is via channels.
*/
type ICM20948 struct {
	i2cbus                embd.I2CBus
	polling               bool    // Set once the polling loop has started; from then on only the loop talks to the chip
	scaleGyro, scaleAccel float64 // Max sensor reading for value 2**15-1
	sampleRate            int
	enableMag             bool
	magErr                error // Why the magnetometer isn't running; nil if it is
	muMag                 sync.Mutex
	magReady              bool
	mpuCalData
	C              <-chan *MPUData // Current instantaneous sensor values
	CAvg           <-chan *MPUData // Average sensor values (since CAvg last read)
	CBuf           <-chan *MPUData // Buffer of instantaneous sensor values
	cC, cAvg, cBuf chan *MPUData
	cMagRestart    chan chan error // Requests to set up the magnetometer again
	cRequest       chan request    // Settings changes, carried out by the polling loop between readings
	cClose         chan struct{}   // Closed to stop polling
	cDone          chan struct{}   // Closed when polling has stopped
	closeOnce      sync.Once
}

/*
NewICM20948 creates a new ICM20948 object according to the supplied parameters.  If there is no ICM20948 available or there
is an error creating the object, an error is returned.

A magnetometer that doesn't start is not an error here, because the gyro and accelerometer are still useful. It is
reported in MagError with every reading, and RestartMag tries again.
*/
func NewICM20948(i2cbus *embd.I2CBus, sensitivityGyro, sensitivityAccel, sampleRate int, enableMag bool, applyHWOffsets bool) (*ICM20948, error) {
	var mpu = new(ICM20948)
	if err := mpu.mpuCalData.load(); err != nil {
		mpu.mpuCalData.reset()
	}

	mpu.sampleRate = sampleRate
	mpu.enableMag = enableMag

	mpu.i2cbus = *i2cbus

	mpu.setRegBank(0)

	// Initialization of MPU
	// Reset device.
	if err := mpu.i2cWrite(ICMREG_PWR_MGMT_1, BIT_H_RESET); err != nil {
		return nil, errors.New("Error resetting ICM20948")
	}

	// Wake up chip.
	time.Sleep(100 * time.Millisecond)
	// CLKSEL = 1.
	// From ICM-20948 register map (PWR_MGMT_1):
	//  "NOTE: CLKSEL[2:0] should be set to 1~5 to achieve full gyroscope performance."
	if err := mpu.i2cWrite(ICMREG_PWR_MGMT_1, 0x01); err != nil {
		return nil, errors.New("Error waking ICM20948")
	}

	// Set Gyro and Accel sensitivities
	if err := mpu.SetGyroSensitivity(sensitivityGyro); err != nil {
		log.Println(err)
	}

	if err := mpu.SetAccelSensitivity(sensitivityAccel); err != nil {
		log.Println(err)
	}

	sampRate := byte(1125/mpu.sampleRate - 1)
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
	if err := mpu.SetGyroSampleRate(sampRate); err != nil {
		return nil, err
	}

	if err := mpu.SetAccelSampleRate(sampRate); err != nil {
		return nil, err
	}

	if applyHWOffsets {
		if err := mpu.ReadAccelBias(sensitivityAccel); err != nil {
			return nil, err
		}
		if err := mpu.ReadGyroBias(sensitivityGyro); err != nil {
			return nil, err
		}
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
	mpu.cRequest = make(chan request)

	mpu.polling = true
	go mpu.readSensors()

	// Give the IMU time to fully initialize and then clear out any bad values from the averages.
	time.Sleep(500 * time.Millisecond) // Make sure it's ready
	<-mpu.CAvg                         // Discard the first readings.

	return mpu, nil
}

// readGyroAccel reads all accelerometer, gyro and temperature registers at once, so they are from the same sample.
func (mpu *ICM20948) readGyroAccel() (g, a [3]int16, tmp int16, err error) {
	var b [14]byte // accel X Y Z, gyro X Y Z, temperature; high byte first
	err = mpu.i2cbus.ReadFromReg(MPU_ADDRESS, ICMREG_ACCEL_XOUT_H, b[:])
	if err != nil {
		err = fmt.Errorf("ICM20948 Error: couldn't read gyro/accel: %v", err)
		return
	}
	for i := range a {
		a[i] = word(b[2*i:])
		g[i] = word(b[6+2*i:])
	}
	tmp = word(b[12:])
	return
}

func word(b []byte) int16 { return int16(uint16(b[0])<<8 | uint16(b[1])) }

// readSensors polls the gyro, accelerometer and magnetometer sensors as well as the die temperature.
// Communication is via channels.
func (mpu *ICM20948) readSensors() {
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
		curdata       = &MPUData{GAError: errors.New("ICM20948 Error: no data yet")}
	)

	defer close(mpu.cDone)
	defer close(mpu.cC)
	defer close(mpu.cAvg)
	defer close(mpu.cBuf)

	// The magnetometer is read as fast as it can measure, whatever the gyro's rate: each reading is noisy
	// (the fan's rotor adds to it), and more of them in each average means less noise.
	magSampleRate := ak09916MaxRate

	clock := time.NewTicker(time.Duration(int(1125.0/float32(mpu.sampleRate)+0.5)) * time.Millisecond)
	defer clock.Stop()
	clockMag := time.NewTicker(time.Duration(int(1125.0/float32(magSampleRate)+0.5)) * time.Millisecond)
	defer clockMag.Stop()

	makeMPUData := func() *MPUData {
		d := MPUData{
			G1:      (float64(g[0]) - mpu.G01) * mpu.scaleGyro,
			G2:      (float64(g[1]) - mpu.G02) * mpu.scaleGyro,
			G3:      (float64(g[2]) - mpu.G03) * mpu.scaleGyro,
			A1:      (float64(a[0]) - mpu.A01) * mpu.scaleAccel,
			A2:      (float64(a[1]) - mpu.A02) * mpu.scaleAccel,
			A3:      (float64(a[2]) - mpu.A03) * mpu.scaleAccel,
			Temp:    float64(tmp)/333.87 + 21.0,
			GAError: gaError, MagError: magError,
			N: 1, NM: 1,
			T: t, TM: tm,
		}
		d.M1, d.M2, d.M3 = alignMag(float64(m[0]), float64(m[1]), float64(m[2]))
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
			d.G1 = (avg[0]/n - mpu.G01) * mpu.scaleGyro
			d.G2 = (avg[1]/n - mpu.G02) * mpu.scaleGyro
			d.G3 = (avg[2]/n - mpu.G03) * mpu.scaleGyro
			d.A1 = (ava[0]/n - mpu.A01) * mpu.scaleAccel
			d.A2 = (ava[1]/n - mpu.A02) * mpu.scaleAccel
			d.A3 = (ava[2]/n - mpu.A03) * mpu.scaleAccel
			d.Temp = (avtmp/n)/333.87 + 21.0
			d.N = int(n + 0.5)
			d.T = t
			d.DT = t.Sub(t0)
		} else if d.GAError = gaError; d.GAError == nil {
			d.GAError = errors.New("ICM20948 Error: No new accel/gyro values")
		}
		if nm > 0 {
			d.M1, d.M2, d.M3 = alignMag(avm[0]/nm, avm[1]/nm, avm[2]/nm)
			d.NM = int(nm + 0.5)
			d.TM = tm
			d.DTM = tm.Sub(t0m)
		} else if d.MagError = magError; d.MagError == nil {
			d.MagError = errors.New("ICM20948 Error: No new magnetometer values")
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
			m1, err := mpu.readMag()
			if err == errMagNotReady {
				continue // the same measurement as last time; not a fault
			}
			if magError = err; magError == nil {
				m, tm = m1, now
				for i := range m {
					avm[i] += float64(m[i])
				}
				nm++
			}
		case req := <-mpu.cRequest:
			req.result <- req.do()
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

// request is a settings change for the polling loop to carry out.
type request struct {
	do     func() error
	result chan error
}

// onPoller runs f where it can't interfere with reading the chip. Settings changes switch register
// banks, so once the polling loop is running only the loop talks to the chip: f is handed to it and
// run between two readings. Before that (during NewICM20948) f simply runs here.
func (mpu *ICM20948) onPoller(f func() error) error {
	if !mpu.polling {
		return f()
	}
	req := request{do: f, result: make(chan error, 1)}
	select {
	case mpu.cRequest <- req:
		return <-req.result
	case <-mpu.cDone:
		return errors.New("ICM20948 Error: the driver has been closed")
	}
}

// CloseMPU stops the driver from reading the MPU, and waits until it has stopped.
func (mpu *ICM20948) CloseMPU() {
	mpu.closeOnce.Do(func() { close(mpu.cClose) })
	<-mpu.cDone
}

// SetGyroSampleRate changes the sampling rate of the gyro on the MPU.
func (mpu *ICM20948) SetGyroSampleRate(rate byte) error {
	return mpu.onPoller(func() error { return mpu.setGyroSampleRate(rate) })
}

func (mpu *ICM20948) setGyroSampleRate(rate byte) (err error) {
	// Gyro config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

	errWrite := mpu.i2cWrite(ICMREG_GYRO_SMPLRT_DIV, byte(rate)) // Set sample rate to chosen
	if errWrite != nil {
		err = fmt.Errorf("ICM20948 Error: Couldn't set sample rate: %s", errWrite.Error())
	}
	return
}

// SetAccelSampleRate changes the sampling rate of the accelerometer on the MPU.
func (mpu *ICM20948) SetAccelSampleRate(rate byte) error {
	return mpu.onPoller(func() error { return mpu.setAccelSampleRate(rate) })
}

func (mpu *ICM20948) setAccelSampleRate(rate byte) (err error) {
	// Gyro config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

	errWrite := mpu.i2cWrite(ICMREG_ACCEL_SMPLRT_DIV_2, byte(rate)) // Set sample rate to chosen
	if errWrite != nil {
		err = fmt.Errorf("ICM20948 Error: Couldn't set sample rate: %s", errWrite.Error())
	}
	return
}

// SetGyroLPF sets the low pass filter for the gyro.
func (mpu *ICM20948) SetGyroLPF(rate byte) error {
	return mpu.onPoller(func() error { return mpu.setGyroLPF(rate) })
}

func (mpu *ICM20948) setGyroLPF(rate byte) (err error) {
	var r byte

	// Gyro config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

	cfg, err := mpu.i2cRead(ICMREG_GYRO_CONFIG)
	if err != nil {
		return errors.New("ICM20948 Error: SetGyroLPF error reading chip")
	}

	switch {
	case rate >= 197:
		r = BITS_DLPF_GYRO_CFG_197HZ
	case rate >= 152:
		r = BITS_DLPF_GYRO_CFG_152HZ
	case rate >= 120:
		r = BITS_DLPF_GYRO_CFG_120HZ
	case rate >= 51:
		r = BITS_DLPF_GYRO_CFG_51HZ
	case rate >= 24:
		r = BITS_DLPF_GYRO_CFG_24HZ
	case rate >= 12:
		r = BITS_DLPF_GYRO_CFG_12HZ
	default:
		r = BITS_DLPF_GYRO_CFG_6HZ
	}

	// Keep only the full-scale bits (2:1). OR-ing onto the old value would keep the old filter bits too.
	cfg = cfg&0x06 | r

	errWrite := mpu.i2cWrite(ICMREG_GYRO_CONFIG, cfg)
	if errWrite != nil {
		err = fmt.Errorf("ICM20948 Error: couldn't set Gyro LPF: %s", errWrite.Error())
	}
	return
}

// SetAccelLPF sets the low pass filter for the accelerometer.
func (mpu *ICM20948) SetAccelLPF(rate byte) error {
	return mpu.onPoller(func() error { return mpu.setAccelLPF(rate) })
}

func (mpu *ICM20948) setAccelLPF(rate byte) (err error) {
	var r byte

	// Accel config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

	cfg, err := mpu.i2cRead(ICMREG_ACCEL_CONFIG)
	if err != nil {
		return errors.New("ICM20948 Error: SetAccelLPF error reading chip")
	}

	switch {
	case rate >= 246:
		r = BITS_DLPF_ACCEL_CFG_246HZ
	case rate >= 111:
		r = BITS_DLPF_ACCEL_CFG_111HZ
	case rate >= 50:
		r = BITS_DLPF_ACCEL_CFG_50HZ
	case rate >= 24:
		r = BITS_DLPF_ACCEL_CFG_24HZ
	case rate >= 12:
		r = BITS_DLPF_ACCEL_CFG_12HZ
	default:
		r = BITS_DLPF_ACCEL_CFG_5HZ
	}

	// Keep only the full-scale bits (2:1). OR-ing onto the old value would keep the old filter bits too.
	cfg = cfg&0x06 | r

	errWrite := mpu.i2cWrite(ICMREG_ACCEL_CONFIG, cfg)
	if errWrite != nil {
		err = fmt.Errorf("ICM20948 Error: couldn't set Accel LPF: %s", errWrite.Error())
	}
	return
}

// EnableGyroBiasCal enables or disables motion bias compensation for the gyro.
// For flying we generally do not want this!
func (mpu *ICM20948) EnableGyroBiasCal(enable bool) error {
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

// SampleRate returns the current sample rate of the ICM20948, in Hz.
func (mpu *ICM20948) SampleRate() int {
	return mpu.sampleRate
}

// MagEnabled returns whether or not the magnetometer is being read.
func (mpu *ICM20948) MagEnabled() bool {
	return mpu.enableMag
}

// SetGyroSensitivity sets the gyro sensitivity of the ICM20948; it must be one of the following values:
// 250, 500, 1000, 2000 (all in deg/s).
func (mpu *ICM20948) SetGyroSensitivity(sensitivityGyro int) error {
	return mpu.onPoller(func() error { return mpu.setGyroSensitivity(sensitivityGyro) })
}

func (mpu *ICM20948) setGyroSensitivity(sensitivityGyro int) (err error) {
	var sensGyro byte

	// Gyro config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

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
		err = fmt.Errorf("ICM20948 Error: %d is not a valid gyro sensitivity", sensitivityGyro)
	}

	if errWrite := mpu.i2cWrite(ICMREG_GYRO_CONFIG, sensGyro); errWrite != nil {
		err = errors.New("ICM20948 Error: couldn't set gyro sensitivity")
	}

	return
}

func (mpu *ICM20948) setRegBank(bank byte) error {
	return mpu.i2cWrite(ICMREG_BANK_SEL, bank<<4)
}

// SetAccelSensitivity sets the accelerometer sensitivity of the ICM20948; it must be one of the following values:
// 2, 4, 8, 16, all in G (gravity).
func (mpu *ICM20948) SetAccelSensitivity(sensitivityAccel int) error {
	return mpu.onPoller(func() error { return mpu.setAccelSensitivity(sensitivityAccel) })
}

func (mpu *ICM20948) setAccelSensitivity(sensitivityAccel int) error {
	var sensAccel byte

	// Accel config registers on Bank 2.
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}

	defer mpu.setRegBank(0)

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
		return fmt.Errorf("ICM20948 Error: %d is not a valid accel sensitivity", sensitivityAccel)
	}

	if errWrite := mpu.i2cWrite(ICMREG_ACCEL_CONFIG, sensAccel); errWrite != nil {
		return errors.New("ICM20948 Error: couldn't set accel sensitivity")
	}

	return nil
}

// ReadAccelBias reads the bias accelerometer value stored on the chip.
// These values are set at the factory.
func (mpu *ICM20948) ReadAccelBias(sensitivityAccel int) error {
	return mpu.onPoller(func() error { return mpu.readAccelBias(sensitivityAccel) })
}

func (mpu *ICM20948) readAccelBias(sensitivityAccel int) error {
	if errWrite := mpu.setRegBank(1); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}
	defer mpu.setRegBank(0)

	a0x, err := mpu.i2cRead2(ICMREG_XA_OFFSET_H)
	if err != nil {
		return errors.New("ICM20948 Error: ReadAccelBias error reading chip")
	}
	a0y, err := mpu.i2cRead2(ICMREG_YA_OFFSET_H)
	if err != nil {
		return errors.New("ICM20948 Error: ReadAccelBias error reading chip")
	}
	a0z, err := mpu.i2cRead2(ICMREG_ZA_OFFSET_H)
	if err != nil {
		return errors.New("ICM20948 Error: ReadAccelBias error reading chip")
	}

	switch sensitivityAccel {
	case 16:
		mpu.A01 = float64(a0x >> 1)
		mpu.A02 = float64(a0y >> 1)
		mpu.A03 = float64(a0z >> 1)
	case 8:
		mpu.A01 = float64(a0x)
		mpu.A02 = float64(a0y)
		mpu.A03 = float64(a0z)
	case 4:
		mpu.A01 = float64(a0x << 1)
		mpu.A02 = float64(a0y << 1)
		mpu.A03 = float64(a0z << 1)
	case 2:
		mpu.A01 = float64(a0x << 2)
		mpu.A02 = float64(a0y << 2)
		mpu.A03 = float64(a0z << 2)
	default:
		return fmt.Errorf("ICM20948 Error: %d is not a valid acceleration sensitivity", sensitivityAccel)
	}

	return nil
}

// ReadGyroBias reads the bias gyro value stored on the chip.
// These values are set at the factory.
func (mpu *ICM20948) ReadGyroBias(sensitivityGyro int) error {
	return mpu.onPoller(func() error { return mpu.readGyroBias(sensitivityGyro) })
}

func (mpu *ICM20948) readGyroBias(sensitivityGyro int) error {
	if errWrite := mpu.setRegBank(2); errWrite != nil {
		return errors.New("ICM20948 Error: change register bank.")
	}
	defer mpu.setRegBank(0)

	g0x, err := mpu.i2cRead2(ICMREG_XG_OFFS_USRH)
	if err != nil {
		return errors.New("ICM20948 Error: ReadGyroBias error reading chip")
	}
	g0y, err := mpu.i2cRead2(ICMREG_YG_OFFS_USRH)
	if err != nil {
		return errors.New("ICM20948 Error: ReadGyroBias error reading chip")
	}
	g0z, err := mpu.i2cRead2(ICMREG_ZG_OFFS_USRH)
	if err != nil {
		return errors.New("ICM20948 Error: ReadGyroBias error reading chip")
	}

	switch sensitivityGyro {
	case 2000:
		mpu.G01 = float64(g0x >> 1)
		mpu.G02 = float64(g0y >> 1)
		mpu.G03 = float64(g0z >> 1)
	case 1000:
		mpu.G01 = float64(g0x)
		mpu.G02 = float64(g0y)
		mpu.G03 = float64(g0z)
	case 500:
		mpu.G01 = float64(g0x << 1)
		mpu.G02 = float64(g0y << 1)
		mpu.G03 = float64(g0z << 1)
	case 250:
		mpu.G01 = float64(g0x << 2)
		mpu.G02 = float64(g0y << 2)
		mpu.G03 = float64(g0z << 2)
	default:
		return fmt.Errorf("ICM20948 Error: %d is not a valid gyro sensitivity", sensitivityGyro)
	}

	return nil
}

func (mpu *ICM20948) i2cWrite(register, value byte) (err error) {

	if errWrite := mpu.i2cbus.WriteByteToReg(MPU_ADDRESS, register, value); errWrite != nil {
		err = fmt.Errorf("ICM20948 Error writing %X to %X: %s\n",
			value, register, errWrite.Error())
	} else {
		time.Sleep(time.Millisecond)
	}
	return
}

func (mpu *ICM20948) i2cRead(register byte) (value uint8, err error) {
	value, errWrite := mpu.i2cbus.ReadByteFromReg(MPU_ADDRESS, register)
	if errWrite != nil {
		err = fmt.Errorf("i2cRead error: %s", errWrite.Error())
	}
	return
}

func (mpu *ICM20948) i2cRead2(register byte) (value int16, err error) {

	v, errWrite := mpu.i2cbus.ReadWordFromReg(MPU_ADDRESS, register)
	if errWrite != nil {
		err = fmt.Errorf("ICM20948 Error reading %x: %s\n", register, errWrite.Error())
	} else {
		value = int16(v)
	}
	return
}

func (mpu *ICM20948) memWrite(addr uint16, data *[]byte) error {
	var err error
	var tmp = make([]byte, 2)

	tmp[0] = byte(addr >> 8)
	tmp[1] = byte(addr & 0xFF)

	// Check memory bank boundaries
	if tmp[1]+byte(len(*data)) > MPU_BANK_SIZE {
		return errors.New("Bad address: writing outside of memory bank boundaries")
	}

	err = mpu.i2cbus.WriteToReg(MPU_ADDRESS, ICMREG_BANK_SEL, tmp)
	if err != nil {
		return fmt.Errorf("ICM20948 Error selecting memory bank: %s\n", err.Error())
	}

	err = mpu.i2cbus.WriteToReg(MPU_ADDRESS, ICMREG_MEM_R_W, *data)
	if err != nil {
		return fmt.Errorf("ICM20948 Error writing to the memory bank: %s\n", err.Error())
	}

	return nil
}
