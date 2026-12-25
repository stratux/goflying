package icm20948

import (
	"errors"
	"math"
	"sync"
	"testing"
	"time"

	"github.com/kidoman/embd"
)

// fakeChip imitates the parts of an ICM-20948 and its AK09916 magnetometer that the driver uses,
// including the register banks.
type fakeChip struct {
	embd.I2CBus // unused methods
	mu          sync.Mutex
	bank        byte
	icm         [4][256]byte
	ak          [256]byte
	mag         [3]int16 // counts, magnetometer axes
	noMag, dead bool     // not fitted / not measuring until reset
	busFail     bool
	overflow    bool
	wrongBank   int // reads of bank 0 data while another bank was selected
	reads       int
}

func newFake() *fakeChip {
	f := &fakeChip{mag: [3]int16{100, 200, -300}}
	f.reset()
	return f
}

func (f *fakeChip) reset() {
	f.icm = [4][256]byte{}
	f.bank = 0
	// Accel 0, 0, +1 g at 4 g full scale; gyro 50, 0, 0 counts; temperature.
	copy(f.icm[0][0x2D:], []byte{0, 0, 0, 0, 0x20, 0, 0, 50, 0, 0, 0, 0, 0, 10})
	f.icm[0][0x05] = 0x40 // LP_CONFIG after reset
}

func (f *fakeChip) akRead(r byte) byte {
	on := !f.dead && (f.ak[0x31] == 0x08 || f.ak[0x31] == 0x01)
	switch {
	case r == 0x01:
		return 0x09
	case r == 0x10 && on:
		return 1
	case r >= 0x11 && r <= 0x16 && on:
		w := uint16(f.mag[(r-0x11)/2])
		if r%2 == 1 {
			return byte(w) // low byte first
		}
		return byte(w >> 8)
	case r == 0x18 && f.overflow:
		return 0x08
	}
	return f.ak[r]
}

// runMaster does what the ICM-20948's I2C master does at each sample.
func (f *fakeChip) runMaster() {
	b0, b3 := &f.icm[0], &f.icm[3]
	if b0[0x03]&0x20 == 0 || f.noMag {
		return
	}
	if c := b3[0x05]; c&0x80 != 0 && b3[0x03] == 0x8C {
		for i := 0; i < int(c&0x0F); i++ {
			b0[0x3B+i] = f.akRead(b3[0x04] + byte(i))
		}
	}
}

func (f *fakeChip) ReadFromReg(addr, reg byte, v []byte) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.reads++
	if f.busFail {
		return errors.New("bus error")
	}
	if addr == 0x0C {
		if f.noMag || f.icm[0][0x0F]&2 == 0 || f.icm[0][0x03]&0x20 != 0 {
			return errors.New("no device")
		}
		for i := range v {
			v[i] = f.akRead(reg + byte(i))
		}
		if f.ak[0x31] == 0x01 && int(reg)+len(v) > 0x18 { // single measurement done: back to power-down
			f.ak[0x31] = 0
		}
		return nil
	}
	if reg == 0x7F {
		v[0] = f.bank << 4
		return nil
	}
	if f.bank != 0 && (reg == 0x2D || reg == 0x3B) {
		f.wrongBank++
	}
	if f.bank == 0 && reg == 0x3B {
		f.runMaster()
	}
	copy(v, f.icm[f.bank][reg:])
	return nil
}

func (f *fakeChip) ReadByteFromReg(addr, reg byte) (byte, error) {
	var b [1]byte
	err := f.ReadFromReg(addr, reg, b[:])
	return b[0], err
}

func (f *fakeChip) ReadWordFromReg(addr, reg byte) (uint16, error) {
	var b [2]byte
	err := f.ReadFromReg(addr, reg, b[:])
	return uint16(b[0])<<8 | uint16(b[1]), err
}

func (f *fakeChip) WriteByteToReg(addr, reg, v byte) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	if f.busFail {
		return errors.New("bus error")
	}
	if addr == 0x0C {
		if f.noMag || f.icm[0][0x0F]&2 == 0 {
			return errors.New("no device")
		}
		if reg == 0x32 && v == 1 {
			f.dead = false
			f.ak[0x31] = 0
			return nil
		}
		f.ak[reg] = v
		return nil
	}
	switch {
	case reg == 0x7F:
		f.bank = v >> 4 & 3
	case f.bank == 0 && reg == 0x06 && v&0x80 != 0:
		f.reset()
	default:
		f.icm[f.bank][reg] = v
	}
	return nil
}

func (f *fakeChip) WriteToReg(addr, reg byte, v []byte) error { return nil }

func (f *fakeChip) set(fn func()) { f.mu.Lock(); fn(); f.mu.Unlock() }

func start(t *testing.T, f *fakeChip) *ICM20948 {
	t.Helper()
	var bus embd.I2CBus = f
	mpu, err := NewICM20948(&bus, 250, 4, 50, true, false)
	if err != nil {
		t.Fatal(err)
	}
	return mpu
}

// next discards the running average and returns one made only from new readings.
func next(mpu *ICM20948) *MPUData {
	<-mpu.CAvg
	time.Sleep(100 * time.Millisecond)
	return <-mpu.CAvg
}

func near(t *testing.T, name string, got, want float64) {
	t.Helper()
	if math.Abs(got-want) > 0.03 {
		t.Errorf("%s = %.3f, want %.3f", name, got, want)
	}
}

func TestReadings(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	d := next(mpu)
	if d.GAError != nil || d.MagError != nil {
		t.Fatal(d.GAError, d.MagError)
	}
	// Counts 100, 200, -300 at 0.15 uT, with Y and Z reversed.
	near(t, "M1", d.M1, 15)
	near(t, "M2", d.M2, -30)
	near(t, "M3", d.M3, 45)
	near(t, "A3", d.A3, 8192*4.0/32767)
	near(t, "G1", d.G1, 50*250.0/32767)
	if c := <-mpu.C; math.Abs(c.M2+30) > 0.03 {
		t.Errorf("current M2 = %.3f", c.M2)
	}
	if !mpu.MagReady() {
		t.Error("MagReady false")
	}
	f.set(func() {
		if f.icm[0][0x0F]&2 == 0 || f.icm[0][0x03]&0x20 != 0 {
			t.Errorf("want bypass on and the relay off: INT_PIN_CFG %#x, USER_CTRL %#x", f.icm[0][0x0F], f.icm[0][0x03])
		}
		if f.bank != 0 {
			t.Error("left in bank", f.bank)
		}
	})
}

// The filter used to be OR-ed onto the old setting, so a second call couldn't change it.
func TestFilterCanChange(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	mpu.SetGyroLPF(25)
	mpu.SetAccelLPF(25)
	f.set(func() {
		if g := f.icm[2][0x01]; g != BITS_DLPF_GYRO_CFG_24HZ|BITS_FS_250DPS {
			t.Errorf("GYRO_CONFIG %#x", g)
		}
		if a := f.icm[2][0x14]; a != BITS_DLPF_ACCEL_CFG_24HZ|BITS_FS_4G {
			t.Errorf("ACCEL_CONFIG %#x", a)
		}
	})
}

// Changing settings while the driver reads must not make it read data registers in the wrong bank.
func TestBanksWhileRunning(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	stop := time.Now().Add(500 * time.Millisecond)
	for time.Now().Before(stop) {
		mpu.SetGyroLPF(25)
		mpu.SetAccelLPF(25)
	}
	f.set(func() {
		if f.wrongBank != 0 {
			t.Errorf("%d reads in the wrong bank", f.wrongBank)
		}
	})
	if d := next(mpu); d.GAError != nil {
		t.Error(d.GAError)
	}
}

func TestMagRestart(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	f.set(func() { f.dead = true })
	time.Sleep(50 * time.Millisecond)
	d := next(mpu)
	if d.MagError == nil || d.GAError != nil {
		t.Error("dead magnetometer: want only a magnetometer error, got", d.MagError, d.GAError)
	}
	if err := mpu.RestartMag(); err != nil {
		t.Fatal(err)
	}
	d = next(mpu)
	if d.MagError != nil {
		t.Error("after restart:", d.MagError)
	}
	near(t, "M3", d.M3, 45)
}

func TestNoMagnetometer(t *testing.T) {
	f := newFake()
	f.noMag = true
	mpu := start(t, f)
	defer mpu.CloseMPU()
	d := next(mpu)
	if d.GAError != nil || d.MagError == nil {
		t.Error("want working gyro/accel and a magnetometer error, got", d.GAError, d.MagError)
	}
	t.Log(d.MagError)
	if mpu.MagReady() {
		t.Error("MagReady true")
	}
	if mpu.RestartMag() == nil {
		t.Error("restart should fail")
	}
}

func TestOverflow(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	f.set(func() { f.overflow = true })
	if d := next(mpu); d.MagError == nil {
		t.Error("overflow not reported")
	}
}

func TestBusError(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	f.set(func() { f.busFail = true })
	if d := next(mpu); d.GAError == nil || d.MagError == nil {
		t.Error("bus failure not reported")
	}
	f.set(func() { f.busFail = false })
	d := next(mpu)
	if d.GAError != nil || d.MagError != nil {
		t.Error("no recovery:", d.GAError, d.MagError)
	}
}

func TestClose(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	mpu.CloseMPU()
	var n int
	f.set(func() { n = f.reads })
	time.Sleep(100 * time.Millisecond)
	f.set(func() {
		if f.reads != n {
			t.Error("still polling after CloseMPU")
		}
	})
	mpu.CloseMPU()
	if mpu.RestartMag() == nil {
		t.Error("restart after close should fail")
	}
}

// The magnetometer on the first real board fell asleep by itself. The driver must keep getting readings.
func TestMagFallsAsleep(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	for i := 0; i < 5; i++ {
		f.set(func() { f.ak[0x31] = 0 })
		d := next(mpu)
		if d.MagError != nil || d.NM == 0 {
			t.Fatal("after falling asleep:", d.MagError, d.NM)
		}
		near(t, "M1", d.M1, 15)
	}
}
