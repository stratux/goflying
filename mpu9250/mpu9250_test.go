package mpu9250

import (
	"errors"
	"math"
	"sync"
	"testing"
	"time"

	"github.com/kidoman/embd"
)

// fakeChip imitates the parts of an MPU9250 and its AK8963 magnetometer that the driver uses.
type fakeChip struct {
	embd.I2CBus // unused methods
	mu          sync.Mutex
	mpu, ak     [256]byte
	mag         [3]int16 // counts, magnetometer axes
	asa         [3]byte  // factory values
	noMag, dead bool     // not fitted / not measuring until reset
	busFail     bool
	overflow    bool
	reads       int
}

func newFake() *fakeChip {
	f := &fakeChip{mag: [3]int16{100, 200, -300}, asa: [3]byte{0xAB, 0xAC, 0xA0}}
	f.ak[0] = 0x48
	return f
}

// akRead returns one magnetometer register.
func (f *fakeChip) akRead(r byte) byte {
	on := !f.dead && f.ak[0x0A]&0x0F == 1
	v := f.mag
	if f.ak[0x0A]&0x10 == 0 { // 14-bit mode
		for i := range v {
			v[i] /= 4
		}
	}
	switch {
	case r == 0x02 && on:
		return 1
	case r >= 3 && r <= 8 && on:
		w := uint16(v[(r-3)/2])
		if r%2 == 1 {
			return byte(w)
		}
		return byte(w >> 8)
	case r == 0x09 && f.overflow:
		return 0x18
	case r == 0x09:
		return f.ak[0x0A] & 0x10
	case r == 0x00:
		return f.ak[0]
	case r >= 0x10 && r <= 0x12 && f.ak[0x0A]&0x0F == 0x0F: // ASA, only in fuse ROM mode
		return f.asa[r-0x10]
	}
	return 0
}

// runSlaves does what the MPU9250's I2C master does at each sample.
func (f *fakeChip) runSlaves() {
	if f.mpu[0x6A]&0x20 == 0 || f.noMag {
		return
	}
	if c := f.mpu[0x27]; c&0x80 != 0 && f.mpu[0x25] == 0x8C {
		start, n := f.mpu[0x26], int(c&0x0F)
		for i := 0; i < n; i++ {
			r := start + byte(i)
			if c&0x40 != 0 { // swap pairs
				p := r ^ 1 // 0-1, 2-3
				if c&0x10 != 0 {
					p = ((r - 1) ^ 1) + 1 // 1-2, 3-4
				}
				if int(p)-int(start) >= 0 && int(p)-int(start) < n {
					r = p
				}
			}
			f.mpu[0x49+i] = f.akRead(r)
		}
	}
	if f.mpu[0x2A]&0x80 != 0 && f.mpu[0x28] == 0x0C {
		f.ak[f.mpu[0x29]] = f.mpu[0x64]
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
		if f.noMag || f.mpu[0x37]&2 == 0 || f.mpu[0x6A]&0x20 != 0 {
			return errors.New("no device")
		}
		for i := range v {
			v[i] = f.akRead(reg + byte(i))
		}
		return nil
	}
	if reg == 0x3B || reg == 0x49 {
		f.runSlaves()
	}
	copy(v, f.mpu[reg:])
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
		if f.noMag || f.mpu[0x37]&2 == 0 {
			return errors.New("no device")
		}
		if reg == 0x0B && v == 1 {
			f.dead = false
			f.ak[0x0A] = 0
			return nil
		}
		f.ak[reg] = v
		return nil
	}
	if reg == 0x6B && v == 0x80 {
		f.mpu = [256]byte{}
		copy(f.mpu[0x3B:], []byte{0, 100, 0xFF, 0x9C, 0x20, 0, 0, 0, 0, 50, 0, 60, 0, 70})
		return nil
	}
	f.mpu[reg] = v
	return nil
}

func (f *fakeChip) WriteToReg(addr, reg byte, v []byte) error { return nil }

func (f *fakeChip) set(fn func()) { f.mu.Lock(); fn(); f.mu.Unlock() }

func start(t *testing.T, f *fakeChip) *MPU9250 {
	t.Helper()
	var bus embd.I2CBus = f
	mpu, err := NewMPU9250(&bus, 250, 4, 50, true, false)
	if err != nil {
		t.Fatal(err)
	}
	return mpu
}

// next discards the running average and returns one made only from new readings.
func next(mpu *MPU9250) *MPUData {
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
	mpu := start(t, newFake())
	defer mpu.CloseMPU()
	d := next(mpu)
	if d.GAError != nil || d.MagError != nil {
		t.Fatal(d.GAError, d.MagError)
	}
	// Counts 100, 200, -300 at 0.15 uT, each times (ASA-128)/256+1, with X and Y swapped and Z reversed.
	near(t, "M1", d.M1, 30*(1+44.0/256))
	near(t, "M2", d.M2, 15*(1+43.0/256))
	near(t, "M3", d.M3, 45*(1+32.0/256))
	near(t, "A3", d.A3, 1)
	near(t, "G1", d.G1, 50*250.0/32767)
	c := <-mpu.C
	near(t, "current M1", c.M1, 30*(1+44.0/256))
	if mpu.MagFactory() != [3]byte{0xAB, 0xAC, 0xA0} {
		t.Errorf("factory values % X", mpu.MagFactory())
	}
}

func TestMagRestart(t *testing.T) {
	f := newFake()
	mpu := start(t, f)
	defer mpu.CloseMPU()
	f.set(func() { f.dead = true })
	d := next(mpu)
	if d.MagError == nil || d.GAError != nil {
		t.Error("dead magnetometer: want only a magnetometer error, got", d.MagError, d.GAError)
	}
	begin := time.Now()
	if err := mpu.RestartMag(); err != nil {
		t.Fatal(err)
	}
	t.Log("restart took", time.Since(begin).Round(time.Millisecond))
	d = next(mpu)
	if d.MagError != nil {
		t.Error("after restart:", d.MagError)
	}
	near(t, "M3", d.M3, 45*(1+32.0/256))
}

// Readings with a wrong scale are worse than none.
func TestBadFactoryValues(t *testing.T) {
	f := newFake()
	f.asa[1] = 0xFF
	mpu := start(t, f)
	defer mpu.CloseMPU()
	if d := next(mpu); d.GAError != nil || d.MagError == nil {
		t.Error("want only a magnetometer error, got", d.GAError, d.MagError)
	}
	f.set(func() { f.asa[1] = 0xAC })
	if err := mpu.RestartMag(); err != nil {
		t.Error(err)
	}
	near(t, "M1", next(mpu).M1, 30*(1+44.0/256))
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
	near(t, "A3", d.A3, 1)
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
	mpu.CloseMPU() // a second call must be harmless
	if mpu.RestartMag() == nil {
		t.Error("restart after close should fail")
	}
}
