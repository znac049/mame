// license:BSD-3-Clause
// copyright-holders:SBC3 contributors
/***************************************************************************

    SBC3 -- homebrew 68030 single-board computer

    Hardware:
      MC68030 @ 40 MHz; 25, 33 or 50 MHz by configuration switch
      Optional MC68882 FPU (configuration switch, default not fitted)
      8 MB RAM at $000000 (after reset, the first 8 bytes read the ROM's
          reset vectors until the first access to the ROM)
      RAM bank 1: 8 MB at $10000000 (configuration switch: fitted or
          empty sockets).  As decoded by the glue CPLD with 2Mx8 SRAMs
          (sbc3_glue.v, RAM_MB = 8): A31-A24 are ignored, so the board
          repeats every 16 MB, except that $10000000-$107FFFFF is bank 1
          and $10800000-$10FFFFFF gives a bus error.  Empty sockets still
          get a DSACK: reads float high and writes are lost
      ROM (up to 4 MB) at $C00000
      XR68C681 DUART @ 7.3728 MHz at $AD0001 (odd bytes, every 2nd byte)
          IPL 2, vectored through its IVR
      CompactFlash, 16-bit True IDE, at $AE0000 (registers every 2nd
          byte; CF D0-D7 on CPU D31-D24).  Optionally (configuration
          switch) A4 selects /CS1: alternate status / device control at
          $AE001C
          INTRQ: optionally on IPL 4, auto-vectored (configuration switch)
      MC68230 PI/T at $AF0001 (odd bytes), timer clocked at 10 MHz
          IPL 1, vectored through TIACK/TIVR.  IRQ1 is the PC3/TOUT pin:
          with TCR bits 7-5 = 00x it's a plain port C pin again, and
          asserts IRQ1 if PCDDR/PCDR drive it low (see pit_irq_update)
      DS1307 RTC on I2C, bit-banged on PI/T port C: PC0 = SDA, PC1 = SCL,
          open-drain (PCDR held at 0; a line is pulled low by setting its
          PCDDR bit)
      Optional Mega-Micros Hex Display board at $AB0000 (configuration
          switch): 8 hex digits and 32 binary LEDs.  Byte n ($AB0000+n)
          drives digits 2n+1/2n+2 and binary row n+1; word and long
          writes set 4 or 8 digits.  Only A0-A1 are decoded within the
          64K page.  The board's documentation doesn't describe reads;
          here they return $FF and don't bus-error.
      Optional Mega-Micros ACRTC-3 video card (configuration switch):
          HD63484 ACRTC at $AA0000 (RS = A1: $AA0000 address register /
          status, $AA0002 data; 16-bit accesses), 2CLK = 25.175 MHz / 4
          from the GMIC, in dual access mode with 512 KB of video RAM
          (64 bits wide through two GVACs, 4 bits a pixel); KDA0476
          RAMDAC at $A90000 (RS0 = A1, RS1 = A2, data on the low byte),
          P0-P3 from the GVACs, P4-P7 tied low.  The ACRTC's interrupt
          isn't wired.  Only A1-A2 are decoded within each 64K page.
      SER2 (DUART channel B): -rs232b ikbd is the board's keyboard, a PS/2
          keyboard on KEMOJO's IKBD firmware (see sbc3_ikbd_device).

    Interrupt acknowledge, as decoded by the board:
      level 1  PI/T timer vector (TIVR) when PC7 is TIACK (TCR 10x);
               otherwise nothing answers: a spurious interrupt
      level 2  DUART vector (IVR)
      others   auto-vectored

    Running NetBSD:
      mame sbc3 -hard card.chd -quik netbsd
    loads the kernel ELF file straight into RAM a moment after reset
    (after the ROM, if any, has initialised the DUART) and jumps to its
    entry point.  A raw binary (netbsd.bin) is loaded at $2000 instead.

    The emulation is functional, not timing-accurate: no wait states,
    and the CF is always ready immediately.  Unused addresses between
    RAM and ROM ($800000-$BFFFFF) give a bus error, as on the board.

***************************************************************************/

#include "emu.h"

#include "bus/ata/ataintf.h"
#include "bus/ata/hdd.h"
#include "bus/rs232/rs232.h"
#include "cpu/m68000/m68030.h"
#include "imagedev/snapquik.h"
#include "machine/68230pit.h"
#include "machine/ds1307.h"
#include "machine/keyboard.h"
#include "machine/keyboard.ipp"
#include "machine/mc68681.h"
#include "machine/ram.h"
#include "video/hd63484.h"

#include "emupal.h"
#include "screen.h"

#include "multibyte.h"

#include "sbc3.lh"


namespace {

/***************************************************************************
    KEMOJO keyboard controller (high-level emulation), for SER2

    The SBC-3's keyboard is a PS/2 keyboard on an ATmega328 running KEMOJO
    (github.com/codesmythe/KEMOJO), which speaks the Atari ST's IKBD
    protocol at 9600 baud, 8N1.  This sends what it would: a key's ST scan
    code when it goes down and the code + $80 when it comes up, PS/2-style
    auto-repeat (more downs while a key's held), and $F1 a little while
    after the reset command ($80 $01).  Keys go by position: the host's
    PS/2-layout key in the ST key's place, so F11 and F12 are Help and
    Undo, and Page Up, Page Down, End and Pause are $49, $51, $4F and $46.

    There's no mouse or joystick (Mega-DOS turns them off with $12 and
    $1A); other commands are swallowed along with their parameters.
***************************************************************************/

class sbc3_ikbd_device : public buffered_rs232_device<16>, protected device_matrix_keyboard_interface<15>
{
public:
	sbc3_ikbd_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	static constexpr feature_type imperfect_features() { return feature::KEYBOARD; }

protected:
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual void key_make(u8 row, u8 column) override;
	virtual void key_repeat(u8 row, u8 column) override;
	virtual void key_break(u8 row, u8 column) override;
	virtual void scan_complete() override;
	virtual void received_byte(u8 byte) override;

private:
	static constexpr u8 SC_CTRL = 0x1d, SC_LSHIFT = 0x2a, SC_RSHIFT = 0x36, SC_ALT = 0x38, SC_CAPS = 0x3a;

	TIMER_CALLBACK_MEMBER(reset_done);
	static int param_count(u8 cmd);
	static bool is_modifier(u8 code) { return (code == SC_CTRL) || (code == SC_LSHIFT) || (code == SC_RSHIFT) || (code == SC_ALT); }
	void send(u8 code) { if (!m_paused) transmit_byte(code); }

	emu_timer *m_reset_timer = nullptr;
	u8 m_cmd = 0;               // command being received
	int m_params = 0;           // its parameters still to come
	u8 m_first = 0;             // the first of them
	attotime m_last_rx;         // when the last byte came (KEMOJO drops a half-received command after 50 ms)
	bool m_paused = false;      // $13 pause output .. $11 resume
	u8 m_pending[64];           // the changes seen in this scan of the matrix
	unsigned m_npending = 0;
};

} // anonymous namespace

template class device_matrix_keyboard_interface<15U>;

namespace {

DEFINE_DEVICE_TYPE_PRIVATE(SBC3_IKBD, device_rs232_port_interface, sbc3_ikbd_device, "sbc3_ikbd", "KEMOJO IKBD keyboard (SBC-3 SER2)")

sbc3_ikbd_device::sbc3_ikbd_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: buffered_rs232_device<16>(mconfig, SBC3_IKBD, tag, owner, clock)
	, device_matrix_keyboard_interface(mconfig, *this,
			"ROW0", "ROW1", "ROW2", "ROW3", "ROW4", "ROW5", "ROW6", "ROW7",
			"ROW8", "ROW9", "ROW10", "ROW11", "ROW12", "ROW13", "ROW14")
{
}

INPUT_PORTS_START( sbc3_ikbd )
	PORT_START("ROW0")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Esc") PORT_CODE(KEYCODE_ESC) PORT_CHAR(27)  // $01
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("1 !") PORT_CODE(KEYCODE_1) PORT_CHAR('1') PORT_CHAR('!')  // $02
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("2 \"") PORT_CODE(KEYCODE_2) PORT_CHAR('2') PORT_CHAR('"')  // $03
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("3 \xc2\xa3") PORT_CODE(KEYCODE_3) PORT_CHAR('3') PORT_CHAR(0xa3)  // $04
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("4 $") PORT_CODE(KEYCODE_4) PORT_CHAR('4') PORT_CHAR('$')  // $05
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("5 %") PORT_CODE(KEYCODE_5) PORT_CHAR('5') PORT_CHAR('%')  // $06
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("6 ^") PORT_CODE(KEYCODE_6) PORT_CHAR('6') PORT_CHAR('^')  // $07
	PORT_START("ROW1")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("7 &") PORT_CODE(KEYCODE_7) PORT_CHAR('7') PORT_CHAR('&')  // $08
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("8 *") PORT_CODE(KEYCODE_8) PORT_CHAR('8') PORT_CHAR('*')  // $09
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("9 (") PORT_CODE(KEYCODE_9) PORT_CHAR('9') PORT_CHAR('(')  // $0A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("0 )") PORT_CODE(KEYCODE_0) PORT_CHAR('0') PORT_CHAR(')')  // $0B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("- _") PORT_CODE(KEYCODE_MINUS) PORT_CHAR('-') PORT_CHAR('_')  // $0C
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("= +") PORT_CODE(KEYCODE_EQUALS) PORT_CHAR('=') PORT_CHAR('+')  // $0D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Backspace") PORT_CODE(KEYCODE_BACKSPACE) PORT_CHAR(8)  // $0E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Tab") PORT_CODE(KEYCODE_TAB) PORT_CHAR(9)  // $0F
	PORT_START("ROW2")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Q") PORT_CODE(KEYCODE_Q) PORT_CHAR('q') PORT_CHAR('Q')  // $10
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("W") PORT_CODE(KEYCODE_W) PORT_CHAR('w') PORT_CHAR('W')  // $11
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("E") PORT_CODE(KEYCODE_E) PORT_CHAR('e') PORT_CHAR('E')  // $12
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("R") PORT_CODE(KEYCODE_R) PORT_CHAR('r') PORT_CHAR('R')  // $13
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("T") PORT_CODE(KEYCODE_T) PORT_CHAR('t') PORT_CHAR('T')  // $14
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Y") PORT_CODE(KEYCODE_Y) PORT_CHAR('y') PORT_CHAR('Y')  // $15
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("U") PORT_CODE(KEYCODE_U) PORT_CHAR('u') PORT_CHAR('U')  // $16
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("I") PORT_CODE(KEYCODE_I) PORT_CHAR('i') PORT_CHAR('I')  // $17
	PORT_START("ROW3")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("O") PORT_CODE(KEYCODE_O) PORT_CHAR('o') PORT_CHAR('O')  // $18
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("P") PORT_CODE(KEYCODE_P) PORT_CHAR('p') PORT_CHAR('P')  // $19
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("[ {") PORT_CODE(KEYCODE_OPENBRACE) PORT_CHAR('[') PORT_CHAR('{')  // $1A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("] }") PORT_CODE(KEYCODE_CLOSEBRACE) PORT_CHAR(']') PORT_CHAR('}')  // $1B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Return") PORT_CODE(KEYCODE_ENTER) PORT_CHAR(13)  // $1C
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Control") PORT_CODE(KEYCODE_LCONTROL) PORT_CODE(KEYCODE_RCONTROL) PORT_CHAR(UCHAR_SHIFT_2)  // $1D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("A") PORT_CODE(KEYCODE_A) PORT_CHAR('a') PORT_CHAR('A')  // $1E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("S") PORT_CODE(KEYCODE_S) PORT_CHAR('s') PORT_CHAR('S')  // $1F
	PORT_START("ROW4")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("D") PORT_CODE(KEYCODE_D) PORT_CHAR('d') PORT_CHAR('D')  // $20
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F") PORT_CODE(KEYCODE_F) PORT_CHAR('f') PORT_CHAR('F')  // $21
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("G") PORT_CODE(KEYCODE_G) PORT_CHAR('g') PORT_CHAR('G')  // $22
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("H") PORT_CODE(KEYCODE_H) PORT_CHAR('h') PORT_CHAR('H')  // $23
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("J") PORT_CODE(KEYCODE_J) PORT_CHAR('j') PORT_CHAR('J')  // $24
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("K") PORT_CODE(KEYCODE_K) PORT_CHAR('k') PORT_CHAR('K')  // $25
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("L") PORT_CODE(KEYCODE_L) PORT_CHAR('l') PORT_CHAR('L')  // $26
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("; :") PORT_CODE(KEYCODE_COLON) PORT_CHAR(';') PORT_CHAR(':')  // $27
	PORT_START("ROW5")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("' @") PORT_CODE(KEYCODE_QUOTE) PORT_CHAR('\'') PORT_CHAR('@')  // $28
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("` \xc2\xac") PORT_CODE(KEYCODE_TILDE) PORT_CHAR('`') PORT_CHAR(0xac)  // $29
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Left Shift") PORT_CODE(KEYCODE_LSHIFT) PORT_CHAR(UCHAR_SHIFT_1)  // $2A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("# ~") PORT_CODE(KEYCODE_BACKSLASH) PORT_CHAR('#') PORT_CHAR('~')  // $2B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Z") PORT_CODE(KEYCODE_Z) PORT_CHAR('z') PORT_CHAR('Z')  // $2C
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("X") PORT_CODE(KEYCODE_X) PORT_CHAR('x') PORT_CHAR('X')  // $2D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("C") PORT_CODE(KEYCODE_C) PORT_CHAR('c') PORT_CHAR('C')  // $2E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("V") PORT_CODE(KEYCODE_V) PORT_CHAR('v') PORT_CHAR('V')  // $2F
	PORT_START("ROW6")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("B") PORT_CODE(KEYCODE_B) PORT_CHAR('b') PORT_CHAR('B')  // $30
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("N") PORT_CODE(KEYCODE_N) PORT_CHAR('n') PORT_CHAR('N')  // $31
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("M") PORT_CODE(KEYCODE_M) PORT_CHAR('m') PORT_CHAR('M')  // $32
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(", <") PORT_CODE(KEYCODE_COMMA) PORT_CHAR(',') PORT_CHAR('<')  // $33
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME(". >") PORT_CODE(KEYCODE_STOP) PORT_CHAR('.') PORT_CHAR('>')  // $34
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("/ ?") PORT_CODE(KEYCODE_SLASH) PORT_CHAR('/') PORT_CHAR('?')  // $35
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Right Shift") PORT_CODE(KEYCODE_RSHIFT)  // $36
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("ROW7")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Alternate") PORT_CODE(KEYCODE_LALT) PORT_CODE(KEYCODE_RALT) PORT_CHAR(UCHAR_MAMEKEY(LALT))  // $38
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Space") PORT_CODE(KEYCODE_SPACE) PORT_CHAR(' ')  // $39
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Caps Lock") PORT_CODE(KEYCODE_CAPSLOCK) PORT_CHAR(UCHAR_MAMEKEY(CAPSLOCK))  // $3A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F1") PORT_CODE(KEYCODE_F1) PORT_CHAR(UCHAR_MAMEKEY(F1))  // $3B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F2") PORT_CODE(KEYCODE_F2) PORT_CHAR(UCHAR_MAMEKEY(F2))  // $3C
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F3") PORT_CODE(KEYCODE_F3) PORT_CHAR(UCHAR_MAMEKEY(F3))  // $3D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F4") PORT_CODE(KEYCODE_F4) PORT_CHAR(UCHAR_MAMEKEY(F4))  // $3E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F5") PORT_CODE(KEYCODE_F5) PORT_CHAR(UCHAR_MAMEKEY(F5))  // $3F
	PORT_START("ROW8")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F6") PORT_CODE(KEYCODE_F6) PORT_CHAR(UCHAR_MAMEKEY(F6))  // $40
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F7") PORT_CODE(KEYCODE_F7) PORT_CHAR(UCHAR_MAMEKEY(F7))  // $41
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F8") PORT_CODE(KEYCODE_F8) PORT_CHAR(UCHAR_MAMEKEY(F8))  // $42
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F9") PORT_CODE(KEYCODE_F9) PORT_CHAR(UCHAR_MAMEKEY(F9))  // $43
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("F10") PORT_CODE(KEYCODE_F10) PORT_CHAR(UCHAR_MAMEKEY(F10))  // $44
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Break (Pause)") PORT_CODE(KEYCODE_PAUSE) PORT_CHAR(UCHAR_MAMEKEY(PAUSE))  // $46
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Clr Home") PORT_CODE(KEYCODE_HOME) PORT_CHAR(UCHAR_MAMEKEY(HOME))  // $47
	PORT_START("ROW9")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Up") PORT_CODE(KEYCODE_UP) PORT_CHAR(UCHAR_MAMEKEY(UP))  // $48
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Page Up") PORT_CODE(KEYCODE_PGUP) PORT_CHAR(UCHAR_MAMEKEY(PGUP))  // $49
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad -") PORT_CODE(KEYCODE_MINUS_PAD) PORT_CHAR(UCHAR_MAMEKEY(MINUS_PAD))  // $4A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Left") PORT_CODE(KEYCODE_LEFT) PORT_CHAR(UCHAR_MAMEKEY(LEFT))  // $4B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Right") PORT_CODE(KEYCODE_RIGHT) PORT_CHAR(UCHAR_MAMEKEY(RIGHT))  // $4D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad +") PORT_CODE(KEYCODE_PLUS_PAD) PORT_CHAR(UCHAR_MAMEKEY(PLUS_PAD))  // $4E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("End") PORT_CODE(KEYCODE_END) PORT_CHAR(UCHAR_MAMEKEY(END))  // $4F
	PORT_START("ROW10")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Down") PORT_CODE(KEYCODE_DOWN) PORT_CHAR(UCHAR_MAMEKEY(DOWN))  // $50
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Page Down") PORT_CODE(KEYCODE_PGDN) PORT_CHAR(UCHAR_MAMEKEY(PGDN))  // $51
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Insert") PORT_CODE(KEYCODE_INSERT) PORT_CHAR(UCHAR_MAMEKEY(INSERT))  // $52
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Delete") PORT_CODE(KEYCODE_DEL) PORT_CHAR(UCHAR_MAMEKEY(DEL))  // $53
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("ROW11")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_START("ROW12")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("\\ | (ISO)") PORT_CODE(KEYCODE_BACKSLASH2) PORT_CHAR('\\') PORT_CHAR('|')  // $60
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Undo (F12)") PORT_CODE(KEYCODE_F12) PORT_CHAR(UCHAR_MAMEKEY(F12))  // $61
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Help (F11)") PORT_CODE(KEYCODE_F11) PORT_CHAR(UCHAR_MAMEKEY(F11))  // $62
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad (")  // $63
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad )")  // $64
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad /") PORT_CODE(KEYCODE_SLASH_PAD) PORT_CHAR(UCHAR_MAMEKEY(SLASH_PAD))  // $65
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad *") PORT_CODE(KEYCODE_ASTERISK) PORT_CHAR(UCHAR_MAMEKEY(ASTERISK))  // $66
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 7") PORT_CODE(KEYCODE_7_PAD) PORT_CHAR(UCHAR_MAMEKEY(7_PAD))  // $67
	PORT_START("ROW13")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 8") PORT_CODE(KEYCODE_8_PAD) PORT_CHAR(UCHAR_MAMEKEY(8_PAD))  // $68
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 9") PORT_CODE(KEYCODE_9_PAD) PORT_CHAR(UCHAR_MAMEKEY(9_PAD))  // $69
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 4") PORT_CODE(KEYCODE_4_PAD) PORT_CHAR(UCHAR_MAMEKEY(4_PAD))  // $6A
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 5") PORT_CODE(KEYCODE_5_PAD) PORT_CHAR(UCHAR_MAMEKEY(5_PAD))  // $6B
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 6") PORT_CODE(KEYCODE_6_PAD) PORT_CHAR(UCHAR_MAMEKEY(6_PAD))  // $6C
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 1") PORT_CODE(KEYCODE_1_PAD) PORT_CHAR(UCHAR_MAMEKEY(1_PAD))  // $6D
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 2") PORT_CODE(KEYCODE_2_PAD) PORT_CHAR(UCHAR_MAMEKEY(2_PAD))  // $6E
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 3") PORT_CODE(KEYCODE_3_PAD) PORT_CHAR(UCHAR_MAMEKEY(3_PAD))  // $6F
	PORT_START("ROW14")
	PORT_BIT(0x01, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad 0") PORT_CODE(KEYCODE_0_PAD) PORT_CHAR(UCHAR_MAMEKEY(0_PAD))  // $70
	PORT_BIT(0x02, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad .") PORT_CODE(KEYCODE_DEL_PAD) PORT_CHAR(UCHAR_MAMEKEY(DEL_PAD))  // $71
	PORT_BIT(0x04, IP_ACTIVE_HIGH, IPT_KEYBOARD) PORT_NAME("Keypad Enter") PORT_CODE(KEYCODE_ENTER_PAD) PORT_CHAR(UCHAR_MAMEKEY(ENTER_PAD))  // $72
	PORT_BIT(0x08, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x10, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x20, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x40, IP_ACTIVE_HIGH, IPT_UNUSED)
	PORT_BIT(0x80, IP_ACTIVE_HIGH, IPT_UNUSED)
INPUT_PORTS_END

ioport_constructor sbc3_ikbd_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sbc3_ikbd);
}

void sbc3_ikbd_device::device_start()
{
	buffered_rs232_device<16>::device_start();
	m_reset_timer = timer_alloc(FUNC(sbc3_ikbd_device::reset_done), this);

	save_item(NAME(m_cmd));
	save_item(NAME(m_params));
	save_item(NAME(m_first));
	save_item(NAME(m_last_rx));
	save_item(NAME(m_paused));
}

void sbc3_ikbd_device::device_reset()
{
	buffered_rs232_device<16>::device_reset();

	set_data_frame(1, 8, PARITY_NONE, STOP_BITS_1);
	set_rate(9600);
	receive_register_reset();
	transmit_register_reset();
	clear_fifo();
	output_rxd(1);
	output_dcd(0);
	output_dsr(0);
	output_cts(0);

	m_cmd = 0;
	m_params = 0;
	m_paused = false;
	m_npending = 0;
	m_reset_timer->adjust(attotime::never);

	reset_key_state();
	typematic_stop();
	start_processing(attotime::from_hz(1'200));
}

// How many parameter bytes follow an IKBD command (-1: not a command)
int sbc3_ikbd_device::param_count(u8 cmd)
{
	switch (cmd)
	{
	case 0x07: case 0x17: case 0x80:
		return 1;
	case 0x0a: case 0x0b: case 0x0c: case 0x21: case 0x22:
		return 2;
	case 0x20:
		return 3;               // address and count, then the count's bytes
	case 0x09:
		return 4;
	case 0x0e:
		return 5;
	case 0x19: case 0x1b:
		return 6;
	case 0x08: case 0x0d: case 0x0f: case 0x10: case 0x11: case 0x12: case 0x13:
	case 0x14: case 0x15: case 0x16: case 0x18: case 0x1a: case 0x1c:
		return 0;
	default:
		return ((cmd >= 0x87) && (cmd <= 0x9c)) ? 0 : -1;    // status inquiries
	}
}

void sbc3_ikbd_device::received_byte(u8 byte)
{
	const attotime now = machine().time();
	if (m_params && ((now - m_last_rx) > attotime::from_msec(50)))
		m_params = 0;           // a half-received command, abandoned
	m_last_rx = now;

	if (m_params)
	{
		if ((m_cmd == 0x20) && (m_params == 1))
			m_params += byte;   // memory load: its data follows
		if (m_cmd == 0x80 && byte == 0x01)
		{
			// reset: KEMOJO answers about 60 ms later, with the keys,
			// mouse and joysticks back as they were at power-on
			m_paused = false;
			m_reset_timer->adjust(attotime::from_msec(60));
		}
		m_params--;
		return;
	}

	const int n = param_count(byte);
	if (n < 0)
		return;
	m_cmd = byte;
	m_params = n;
	if (byte == 0x13)
		m_paused = true;
	else if (byte == 0x11)
		m_paused = false;
}

TIMER_CALLBACK_MEMBER(sbc3_ikbd_device::reset_done)
{
	transmit_byte(0xf1);
}

void sbc3_ikbd_device::key_make(u8 row, u8 column)
{
	const u8 code = (row << 3) | column;
	if (m_npending < std::size(m_pending))
		m_pending[m_npending++] = code;

	// PS/2 typematic defaults (500 ms, then about 10.9 a second), not for
	// the shift keys
	if (!is_modifier(code) && (code != SC_CAPS))
		typematic_start(row, column, attotime::from_msec(500), attotime::from_msec(92));
}

void sbc3_ikbd_device::key_repeat(u8 row, u8 column)
{
	send((row << 3) | column);
}

void sbc3_ikbd_device::key_break(u8 row, u8 column)
{
	device_matrix_keyboard_interface::key_break(row, column);
	if (m_npending < std::size(m_pending))
		m_pending[m_npending++] = 0x80 | (row << 3) | column;
}

// Send a scan's changes with the modifiers going down first and coming up
// last, so a shifted key pressed together with Shift (as MAME's natural
// keyboard and paste do) is shifted whatever rows they're in.
void sbc3_ikbd_device::scan_complete()
{
	for (unsigned i = 0; i < m_npending; i++)
		if (!(m_pending[i] & 0x80) && is_modifier(m_pending[i]))
			send(m_pending[i]);
	for (unsigned i = 0; i < m_npending; i++)
		if (!is_modifier(m_pending[i] & 0x7f))
			send(m_pending[i]);
	for (unsigned i = 0; i < m_npending; i++)
		if ((m_pending[i] & 0x80) && is_modifier(m_pending[i] & 0x7f))
			send(m_pending[i]);
	m_npending = 0;
}

void sbc3_rs232_devices(device_slot_interface &device)
{
	default_rs232_devices(device);
	device.option_add("ikbd", SBC3_IKBD);
}

class sbc3_state : public driver_device
{
public:
	sbc3_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_maincpu(*this, "maincpu")
		, m_ram(*this, RAM_TAG)
		, m_rom(*this, "rom")
		, m_duart(*this, "duart")
		, m_pit(*this, "pit")
		, m_ata(*this, "ata")
		, m_rtc(*this, "rtc")
		, m_acrtc(*this, "acrtc")
		, m_screen(*this, "screen")
		, m_config(*this, "CONFIG")
		, m_links(*this, "LINKS")
		, m_hex_digits(*this, "digit%u", 0U)
		, m_hex_bits(*this, "bit%u", 0U)
	{ }

	void sbc3(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;
	virtual void device_post_load() override;

private:
	void mem_map(address_map &map) ATTR_COLD;
	void cpu_space_map(address_map &map) ATTR_COLD;

	u16 cf_reg_r(offs_t reg);
	void cf_reg_w(offs_t reg, u16 data);
	u32 cf_r(offs_t offset, u32 mem_mask);
	void cf_w(offs_t offset, u32 data, u32 mem_mask);
	void cf_irq_w(int state);
	void i2c_update();
	u8 pit_pc_r();
	void pit_tirq_w(int state);
	void pit_irq_update();
	u8 pit_iack_r();
	void bus_error(u32 address, bool read);
	u32 berr_r(offs_t offset, u32 mem_mask);
	void berr_w(offs_t offset, u32 data, u32 mem_mask);
	u32 hexdisp_r(offs_t offset, u32 mem_mask);
	void hexdisp_w(offs_t offset, u32 data, u32 mem_mask);
	void hexdisp_update();
	u8 dac_r(offs_t offset);
	void dac_w(offs_t offset, u8 data);
	void acrtc_vram_map(address_map &map) ATTR_COLD;
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	DECLARE_QUICKLOAD_LOAD_MEMBER(quickload_cb);

	required_device<m68030_device> m_maincpu;
	required_device<ram_device> m_ram;
	required_region_ptr<u32> m_rom;
	required_device<xr68c681_device> m_duart;
	required_device<pit68230_device> m_pit;
	required_device<ata_interface_device> m_ata;
	required_device<i2c_ds1307_device> m_rtc;
	required_device<hd63484_device> m_acrtc;
	required_device<screen_device> m_screen;
	required_ioport m_config;
	required_ioport m_links;
	output_finder<8> m_hex_digits;
	output_finder<32> m_hex_bits;

	memory_passthrough_handler m_overlay_tap;
	memory_passthrough_handler m_pcddr_tap;
	static constexpr u32 EXP_RAM_BASE = 0x10000000;     // RAM bank 1
	static constexpr u32 EXP_RAM_SIZE = 0x00800000;     // 8 MB
	std::unique_ptr<u8[]> m_exp_ram;
	bool m_exp_mapped = false;
	static constexpr u32 HEXDISP_BASE = 0x00ab0000;
	bool m_hexdisp_mapped = false;
	static constexpr u32 ACRTC_BASE = 0x00aa0000;
	static constexpr u32 RAMDAC_BASE = 0x00a90000;
	bool m_acrtc_mapped = false;
	bitmap_ind16 m_acrtc_bitmap;
	rgb_t m_dac_pen[256];
	u8 m_dac_rgb[256 * 3];      // 6-bit values, R G B per entry
	u8 m_dac_windex = 0;        // write address and its R/G/B step
	u8 m_dac_wstep = 0;
	u8 m_dac_rindex = 0;        // read address and its R/G/B step
	u8 m_dac_rstep = 0;
	u8 m_dac_mask = 0xff;
	u32 m_hexdisp = 0;          // latched value, digit 1 in bits 31-28
	u8 m_hexdisp_valid = 0;     // which bytes have been written since power-on
	u8 m_pcddr = 0;
	u8 m_pcdr = 0;              // PI/T port C data latch (as written)
	u8 m_tcr = 0;               // PI/T timer control register
	int m_pit_tirq = 0;         // the PI/T's internal timer interrupt request
	memory_passthrough_handler m_pcdr_tap;
	memory_passthrough_handler m_tcr_tap;
	int m_rtc_sda = 1;
	int m_cf_irq = 0;
};


/***************************************************************************
    Memory map
***************************************************************************/

void sbc3_state::mem_map(address_map &map)
{
	// The on-board decode ignores A24-A31, so the board repeats every
	// 16 MB (the mirrors below), except for $10xxxxxx: RAM bank 1 at
	// $10000000-$107FFFFF and a bus error above it.  Those are installed
	// in machine_start() and machine_reset(), over the mirrors.
	map.unmap_value_high();

	// RAM is installed in machine_start() (its size is configurable),
	// followed by the ROM vector overlay at $0-$7.

	// Nothing else is fitted between RAM and ROM: an access there gets
	// no DSACK and times out with a bus error, which is how the monitor
	// detects missing boards.  The devices below override this.
	map(0x800000, 0xbfffff).mirror(0xff000000).rw(FUNC(sbc3_state::berr_r), FUNC(sbc3_state::berr_w));

	// DUART: registers on the odd byte lane, every 2nd byte.
	map(0xad0000, 0xad001f).mirror(0xff000000).rw(m_duart, FUNC(xr68c681_device::read), FUNC(xr68c681_device::write)).umask32(0x00ff00ff);

	// CompactFlash: 16-bit registers every 2nd byte; A4 selects the
	// command block (/CS0) or the control block (/CS1).
	map(0xae0000, 0xae001f).mirror(0xff000000).rw(FUNC(sbc3_state::cf_r), FUNC(sbc3_state::cf_w));

	// PI/T: registers on the odd byte lane, every 2nd byte.
	map(0xaf0000, 0xaf003f).mirror(0xff000000).rw(m_pit, FUNC(pit68230_device::read), FUNC(pit68230_device::write)).umask32(0x00ff00ff);

	map(0xc00000, 0xffffff).mirror(0xff000000).rom().region("rom", 0);
}

/*
 * Interrupt acknowledge cycles: FC = 7, A19-A16 = 1111, A3-A1 = level,
 * so level n is acknowledged with a byte read of $FFFFFFF1 + 2n.
 */
void sbc3_state::cpu_space_map(address_map &map)
{
	map(0xfffffff3, 0xfffffff3).r(FUNC(sbc3_state::pit_iack_r));
	map(0xfffffff5, 0xfffffff5).lr8(NAME([this] () -> u8 { return m_duart->get_irq_vector(); }));
	map(0xfffffff7, 0xfffffff7).lr8(NAME([] () -> u8 { return m68000_base_device::autovector(3); }));
	map(0xfffffff9, 0xfffffff9).lr8(NAME([] () -> u8 { return m68000_base_device::autovector(4); }));
	map(0xfffffffb, 0xfffffffb).lr8(NAME([] () -> u8 { return m68000_base_device::autovector(5); }));
	map(0xfffffffd, 0xfffffffd).lr8(NAME([] () -> u8 { return m68000_base_device::autovector(6); }));
	map(0xffffffff, 0xffffffff).lr8(NAME([] () -> u8 { return m68000_base_device::autovector(7); }));
}


void sbc3_state::bus_error(u32 address, bool read)
{
	if (!machine().side_effects_disabled())
	{
		// The 68030 reports the logical address: with the MMU on, the
		// one the program used, not the physical one decoded here
		m_maincpu->set_buserror_details(m_maincpu->get_logical_address(address),
				read ? 1 : 0, m_maincpu->get_fc());
		m_maincpu->pulse_input_line(M68K_LINE_BUSERROR, attotime::zero);
	}
}

u32 sbc3_state::berr_r(offs_t offset, u32 mem_mask)
{
	bus_error(0x800000 + offset * 4, true);
	return 0xffffffff;
}

void sbc3_state::berr_w(offs_t offset, u32 data, u32 mem_mask)
{
	bus_error(0x800000 + offset * 4, false);
}


/***************************************************************************
    Mega-Micros Hex Display board

    Four 8-bit latches, one per byte lane, each driving two hex digits and
    eight binary LEDs.  The latches power up holding garbage; here a digit
    pair stays blank until it is first written.
***************************************************************************/

u32 sbc3_state::hexdisp_r(offs_t offset, u32 mem_mask)
{
	return 0xffffffff;
}

void sbc3_state::hexdisp_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_hexdisp);
	for (int n = 0; n < 4; n++)
		if (BIT(mem_mask, 31 - 8 * n))
			m_hexdisp_valid |= 1 << n;
	hexdisp_update();
}

void sbc3_state::hexdisp_update()
{
	// 7-segment patterns for 0-F (TIL311-style: A b C d E F)
	static constexpr u8 SEGS[16] = {
		0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07,
		0x7f, 0x6f, 0x77, 0x7c, 0x39, 0x5e, 0x79, 0x71 };

	for (int d = 0; d < 8; d++)
	{
		const bool valid = BIT(m_hexdisp_valid, d / 2);
		m_hex_digits[d] = valid ? SEGS[(m_hexdisp >> (28 - 4 * d)) & 0xf] : 0;
	}
	for (int b = 0; b < 32; b++)
		m_hex_bits[b] = BIT(m_hexdisp_valid, 3 - b / 8) ? BIT(m_hexdisp, b) : 0;
}


/***************************************************************************
    Mega-Micros ACRTC-3 video card

    The HD63484 draws into 512 KB of DRAM and the GVACs shift it out four
    bits a pixel, the first pixel of each word in its low nibble.  The
    RAMDAC (KDA0476, Bt476-compatible) turns those four bits into one of
    the first 16 of its 256 colours, through its pixel mask.

    RAMDAC registers (RS1:RS0): 0 write address, 1 colour data (R, G, B in
    turn, 6 bits each, then the address steps on), 2 pixel mask, 3 read
    address.
***************************************************************************/

void sbc3_state::acrtc_vram_map(address_map &map)
{
	// 512 KB (256K words); the ACRTC's 20-bit word address wraps on it
	map(0x00000, 0x3ffff).mirror(0xc0000).ram();
}

u8 sbc3_state::dac_r(offs_t offset)
{
	switch (offset & 3)
	{
	case 0:
		return m_dac_windex;
	case 1:
	{
		const u8 data = m_dac_rgb[m_dac_rindex * 3 + m_dac_rstep];
		if (!machine().side_effects_disabled() && ++m_dac_rstep == 3)
		{
			m_dac_rstep = 0;
			m_dac_rindex++;
		}
		return data;
	}
	case 2:
		return m_dac_mask;
	default:
		return m_dac_rindex;
	}
}

void sbc3_state::dac_w(offs_t offset, u8 data)
{
	switch (offset & 3)
	{
	case 0:
		m_dac_windex = data;
		m_dac_wstep = 0;
		break;
	case 1:
		m_dac_rgb[m_dac_windex * 3 + m_dac_wstep] = data & 0x3f;
		if (++m_dac_wstep == 3)
		{
			const u8 *c = &m_dac_rgb[m_dac_windex * 3];
			m_dac_pen[m_dac_windex] = rgb_t(pal6bit(c[0]), pal6bit(c[1]), pal6bit(c[2]));
			m_dac_wstep = 0;
			m_dac_windex++;
		}
		break;
	case 2:
		m_dac_mask = data;
		break;
	default:
		m_dac_rindex = data;
		m_dac_rstep = 0;
		break;
	}
}

u32 sbc3_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (!m_acrtc_mapped)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	// The ACRTC works out its split screens from the top of the area it's
	// given, so always draw the whole visible area.
	const rectangle &vis = screen.visible_area();
	if (m_acrtc_bitmap.width() <= vis.right() || m_acrtc_bitmap.height() <= vis.bottom())
		m_acrtc_bitmap.allocate(std::max(vis.right() + 1, 1024), std::max(vis.bottom() + 1, 1024));
	m_acrtc_bitmap.fill(0, vis);
	m_acrtc->update_screen(screen, m_acrtc_bitmap, vis);

	for (int y = cliprect.top(); y <= cliprect.bottom(); y++)
	{
		const u16 *src = &m_acrtc_bitmap.pix(y);
		u32 *dst = &bitmap.pix(y);
		for (int x = cliprect.left(); x <= cliprect.right(); x++)
			dst[x] = m_dac_pen[(src[x] & 0x0f) & m_dac_mask];
	}
	return 0;
}


/***************************************************************************
    I2C RTC on PI/T port C

    The lines are open-drain with pull-ups: software keeps PCDR at 0 and
    pulls a line low by making it an output in PCDDR.  The PI/T model
    doesn't report direction changes, so the PCDDR writes are watched
    with a tap.
***************************************************************************/

void sbc3_state::i2c_update()
{
	m_rtc->scl_write(BIT(m_pcddr, 1) ? 0 : 1);
	m_rtc->sda_write(BIT(m_pcddr, 0) ? 0 : 1);
}

/*
 * IRQ1 comes from the PI/T's PC3/TOUT pin (active low), and level 1
 * interrupt acknowledges go to PC7/TIACK.  What those pins do depends
 * on TCR bits 7-5:
 *   00x  PC3 and PC7 are port C pins: PC3 is whatever PCDDR/PCDR make it
 *        (an output driven low asserts IRQ1; an input floats high)
 *   01x  PC3 is a square-wave TOUT (not modelled: treated as inactive)
 *   100  TOUT = interrupt request, negated; PC7 = TIACK
 *   101  TOUT = interrupt request, enabled; PC7 = TIACK (vectored)
 *   110  TOUT = interrupt request, negated; PC7 = port pin
 *   111  TOUT = interrupt request, enabled; PC7 = port pin (autovectored)
 * MAME's PI/T model only reports its internal timer request, so the
 * pin logic is done here from shadow copies of TCR, PCDDR and PCDR.
 */
void sbc3_state::pit_irq_update()
{
	bool irq;
	switch (m_tcr & 0xe0)
	{
	case 0x00:
	case 0x20:
		irq = BIT(m_pcddr, 3) && !BIT(m_pcdr, 3);
		break;
	case 0xa0:
	case 0xe0:
		irq = m_pit_tirq;
		break;
	default:
		irq = false;
		break;
	}
	m_maincpu->set_input_line(M68K_IRQ_1, irq ? ASSERT_LINE : CLEAR_LINE);
}

void sbc3_state::pit_tirq_w(int state)
{
	m_pit_tirq = state;
	pit_irq_update();
}

/*
 * The board routes the level 1 acknowledge to PC7/TIACK.  The PI/T only
 * answers it in TIACK mode with its interrupt enabled; otherwise nothing
 * drives DSACK, the cycle ends in a bus error, and the CPU takes the
 * spurious interrupt exception (vector 24).
 */
u8 sbc3_state::pit_iack_r()
{
	if ((m_tcr & 0xe0) == 0xa0)
		return m_pit->irq_tiack();
	return m68000_base_device::autovector(0);  // spurious interrupt
}

u8 sbc3_state::pit_pc_r()
{
	const int sda = !BIT(m_pcddr, 0) && m_rtc_sda;
	const int scl = !BIT(m_pcddr, 1);
	return 0xfc | (scl << 1) | sda;
}


/***************************************************************************
    CompactFlash

    The CF sits on D31-D16 as a 16-bit port with its D0-D7 on CPU
    D31-D24, so every 16-bit value is byte-swapped relative to the ATA
    bus: task-file registers appear in the high byte, and data words
    land in memory in disk byte order.  Register n is at $AE0000 + 2n,
    i.e. the upper or lower half of a 32-bit word.

    Optionally (configuration switch, default off) A4 picks the register
    block; with it off, $AE0010-$AE001F gives a bus error, as on an
    unmodified board.  A4 = 0 drives /CS0, the command block
    ($AE0000-$AE000E, data to status/command); A4 = 1 drives /CS1, the
    control block, whose register 6 is the alternate status (read) and
    device control (write, with nIEN and SRST) at $AE001C.  Register 7
    of the control block, the drive address, is at $AE001E.
***************************************************************************/

u16 sbc3_state::cf_reg_r(offs_t reg)
{
	return BIT(reg, 3) ? m_ata->cs1_r(reg & 7) : m_ata->cs0_r(reg & 7);
}

void sbc3_state::cf_reg_w(offs_t reg, u16 data)
{
	if (BIT(reg, 3))
		m_ata->cs1_w(reg & 7, data);
	else
		m_ata->cs0_w(reg & 7, data);
}

u32 sbc3_state::cf_r(offs_t offset, u32 mem_mask)
{
	u32 data = 0;

	// Control block not wired (configuration switch): bus error, as for
	// any other undecoded address.
	if (BIT(offset, 2) && !BIT(m_config->read(), 6))
	{
		bus_error(0xae0000 + offset * 4, true);
		return 0xffffffff;
	}

	if (ACCESSING_BITS_16_31)
		data |= u32(swapendian_int16(cf_reg_r(offset * 2))) << 16;
	if (ACCESSING_BITS_0_15)
		data |= swapendian_int16(cf_reg_r(offset * 2 + 1));
	return data;
}

void sbc3_state::cf_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (BIT(offset, 2) && !BIT(m_config->read(), 6))
	{
		bus_error(0xae0000 + offset * 4, false);
		return;
	}

	if (ACCESSING_BITS_16_31)
		cf_reg_w(offset * 2, swapendian_int16(u16(data >> 16)));
	if (ACCESSING_BITS_0_15)
		cf_reg_w(offset * 2 + 1, swapendian_int16(u16(data)));
}

void sbc3_state::cf_irq_w(int state)
{
	m_cf_irq = state;
	const bool wired = BIT(m_config->read(), 0);
	m_maincpu->set_input_line(M68K_IRQ_4, (wired && state) ? ASSERT_LINE : CLEAR_LINE);
}


/***************************************************************************
    Quickload: a NetBSD kernel ELF file (or a raw binary for $2000)
***************************************************************************/

QUICKLOAD_LOAD_MEMBER(sbc3_state::quickload_cb)
{
	const u32 ramsize = m_ram->size();
	std::vector<u8> file(image.length());
	u32 entry;

	if (file.size() < 4 || image.fread(&file[0], file.size()) != file.size())
		return std::make_pair(image_error::UNSPECIFIED, "Cannot read the file");

	auto be16 = [&file] (size_t o) -> u32 { return (o + 2 <= file.size()) ? get_u16be(&file[o]) : 0; };
	auto be32 = [&file] (size_t o) -> u32 { return (o + 4 <= file.size()) ? get_u32be(&file[o]) : 0; };
	address_space &space = m_maincpu->space(AS_PROGRAM);

	if (file[0] == 0x7f && file[1] == 'E' && file[2] == 'L' && file[3] == 'F')
	{
		if (file.size() < 52 || file[4] != 1 || file[5] != 2 || be16(16) != 2 || be16(18) != 4)
			return std::make_pair(image_error::INVALIDIMAGE, "Not a 32-bit big-endian 68k ELF executable");

		const u32 phoff = be32(28), phentsize = be16(42), phnum = be16(44);
		if (phentsize < 32 || u64(phoff) + u64(phnum) * phentsize > file.size())
			return std::make_pair(image_error::INVALIDIMAGE, "Bad ELF program headers");

		for (int pass = 0; pass < 2; pass++)
		{
			for (u32 i = 0; i < phnum; i++)
			{
				const size_t ph = phoff + i * phentsize;
				const u32 offset = be32(ph + 4), pa = be32(ph + 12);
				const u32 filesz = be32(ph + 16), memsz = be32(ph + 20);

				if (be32(ph) != 1 || memsz == 0)        // PT_LOAD only
					continue;
				if (pass == 0)
				{
					const bool in_main = u64(pa) + memsz <= ramsize;
					const bool in_exp = m_exp_mapped && pa >= EXP_RAM_BASE && u64(pa) + memsz <= u64(EXP_RAM_BASE) + EXP_RAM_SIZE;
					if (filesz > memsz || u64(offset) + filesz > file.size() || !(in_main || in_exp))
						return std::make_pair(image_error::INVALIDIMAGE, "ELF segment doesn't fit in RAM");
					continue;
				}
				for (u32 n = 0; n < filesz; n++)
					space.write_byte(pa + n, file[offset + n]);
				for (u32 n = filesz; n < memsz; n++)
					space.write_byte(pa + n, 0);
				logerror("quickload: segment %08x-%08x (%u bytes from file)\n", pa, pa + memsz, filesz);
			}
		}
		entry = be32(24);
	}
	else
	{
		constexpr u32 LOAD_ADDR = 0x2000;
		if (LOAD_ADDR + file.size() > ramsize)
			return std::make_pair(image_error::INVALIDLENGTH, "File too large for RAM");
		for (size_t n = 0; n < file.size(); n++)
			space.write_byte(LOAD_ADDR + n, file[n]);
		entry = LOAD_ADDR;
	}

	// Enter it the way a ROM monitor would: supervisor, interrupts off.
	m_maincpu->set_state_int(M68K_SR, 0x2700);
	m_maincpu->set_pc(entry);
	image.message(" Quickload: %u bytes, entry %08x", u32(file.size()), entry);

	return std::make_pair(std::error_condition(), std::string());
}


/***************************************************************************
    Machine
***************************************************************************/

void sbc3_state::machine_start()
{
	address_space &space = m_maincpu->space(AS_PROGRAM);

	// No ROM image: give the CPU a stub that waits in a loop, so that
	// -quik can start a program without a monitor ROM being present.
	if (m_rom[0] == 0xffffffff && m_rom[1] == 0xffffffff)
	{
		m_rom[0] = 0x00002000;      // reset SSP
		m_rom[1] = 0x00c00008;      // reset PC
		m_rom[2] = 0x60fe4e71;      // bra.s * ; nop
	}

	// RAM bank 0 from $0, at most 8 MB.
	const u32 ramsize = std::min<u32>(m_ram->size(), 0x800000);
	space.install_ram(0x000000, ramsize - 1, 0xff000000, m_ram->pointer());

	// $10xxxxxx isn't a copy of the board.  Bank 1 sockets, empty until
	// machine_reset() puts the RAM in (the CPLD still answers, so reads
	// float high and writes go nowhere), then a bus error to $10FFFFFF.
	space.nop_readwrite(EXP_RAM_BASE, EXP_RAM_BASE + EXP_RAM_SIZE - 1);
	space.install_read_handler(0x10800000, 0x10ffffff,
			read32sm_delegate(*this, NAME([this] (offs_t offset) -> u32 { bus_error(0x10800000 + offset * 4, true); return 0xffffffff; })));
	space.install_write_handler(0x10800000, 0x10ffffff,
			write32sm_delegate(*this, NAME([this] (offs_t offset, u32 data) { bus_error(0x10800000 + offset * 4, false); })));

	// Expansion RAM, mapped at the first reset if enabled.
	m_exp_ram = std::make_unique<u8[]>(EXP_RAM_SIZE);
	std::fill_n(m_exp_ram.get(), EXP_RAM_SIZE, 0);
	save_pointer(NAME(m_exp_ram), EXP_RAM_SIZE);

	// PCDDR is register 4: byte $AF0009, the second byte of a 32-bit word.
	m_pcddr_tap = space.install_write_tap(
			0xaf0008, 0xaf000b,
			"pcddr_w",
			[this] (offs_t offset, u32 &data, u32 mem_mask)
			{
				if (ACCESSING_BITS_16_23)
				{
					m_pcddr = u8(data >> 16);
					i2c_update();
					pit_irq_update();
				}
			},
			&m_pcddr_tap);

	// PCDR (register $0C: $AF0019) and TCR (register $10: $AF0021), for
	// the PC3/TOUT pin logic.  Taps run before the PI/T sees the write,
	// which doesn't matter: only the shadows are used.
	m_pcdr_tap = space.install_write_tap(
			0xaf0018, 0xaf001b,
			"pcdr_w",
			[this] (offs_t offset, u32 &data, u32 mem_mask)
			{
				if (ACCESSING_BITS_16_23)
				{
					m_pcdr = u8(data >> 16);
					pit_irq_update();
				}
			},
			&m_pcdr_tap);
	m_tcr_tap = space.install_write_tap(
			0xaf0020, 0xaf0023,
			"tcr_w",
			[this] (offs_t offset, u32 &data, u32 mem_mask)
			{
				if (ACCESSING_BITS_16_23)
				{
					m_tcr = u8(data >> 16);
					pit_irq_update();
				}
			},
			&m_tcr_tap);

	save_item(NAME(m_cf_irq));
	save_item(NAME(m_hexdisp));
	save_item(NAME(m_hexdisp_valid));
	save_item(NAME(m_pcddr));
	save_item(NAME(m_pcdr));
	save_item(NAME(m_tcr));
	save_item(NAME(m_pit_tirq));
	save_item(NAME(m_rtc_sda));

	std::fill(std::begin(m_dac_rgb), std::end(m_dac_rgb), 0);
	std::fill(std::begin(m_dac_pen), std::end(m_dac_pen), rgb_t::black());
	save_item(NAME(m_dac_rgb));
	save_item(NAME(m_dac_windex));
	save_item(NAME(m_dac_wstep));
	save_item(NAME(m_dac_rindex));
	save_item(NAME(m_dac_rstep));
	save_item(NAME(m_dac_mask));
}

void sbc3_state::device_post_load()
{
	for (int i = 0; i < 256; i++)
		m_dac_pen[i] = rgb_t(pal6bit(m_dac_rgb[i * 3]), pal6bit(m_dac_rgb[i * 3 + 1]), pal6bit(m_dac_rgb[i * 3 + 2]));
}

/*
 * After reset the ROM's first 8 bytes (reset SSP and PC) overlay RAM at
 * $0-$7, so the CPU can fetch its reset vectors.  The overlay switches
 * off at the first access to the ROM itself (normally the first
 * instruction fetch), after which $0-$7 is ordinary RAM again.
 */
void sbc3_state::machine_reset()
{
	address_space &space = m_maincpu->space(AS_PROGRAM);

	space.install_rom(0x000000, 0x000007, &m_rom[0]);

	// CPU clock (configuration switch, applied at reset)
	static constexpr u32 cpu_clocks[4] = { 40'000'000, 25'000'000, 33'333'333, 50'000'000 };
	m_maincpu->set_unscaled_clock(cpu_clocks[(m_config->read() >> 4) & 3]);
	logerror("CPU clock %u Hz\n", m_maincpu->unscaled_clock());

	// MC68882 FPU (configuration switch, applied at reset).  Without it,
	// F-line instructions take the F-line trap, as on a board with an
	// empty socket.  The CPU has already been reset by now, so if the
	// setting changed, reset it again so the FPU starts in its reset
	// state.
	const bool fpu = BIT(m_config->read(), 7);
	if (fpu != m_maincpu->get_fpu_enable())
	{
		m_maincpu->set_fpu_enable(fpu);
		m_maincpu->reset();
	}
	logerror("FPU: %s\n", fpu ? "MC68882" : "none");

	// RAM bank 1 (configuration switch; turning it off again needs a
	// restart of MAME).
	if (BIT(m_config->read(), 1) && !m_exp_mapped)
	{
		space.install_ram(EXP_RAM_BASE, EXP_RAM_BASE + EXP_RAM_SIZE - 1, m_exp_ram.get());
		m_exp_mapped = true;
	}

	// Hex Display board: decodes A16-A23 and A0-A1 only, so its four
	// bytes repeat through the 64K page (and every 16 MB, like the rest
	// of the board, but not at $10xxxxxx, where the CPLD gives a bus
	// error).  Not fitted: the page keeps its bus error.
	if (BIT(m_config->read(), 2) && !m_hexdisp_mapped)
	{
		space.install_readwrite_handler(HEXDISP_BASE, HEXDISP_BASE + 3, 0, 0xef00fffc, 0,
				read32s_delegate(*this, FUNC(sbc3_state::hexdisp_r)),
				write32s_delegate(*this, FUNC(sbc3_state::hexdisp_w)));
		m_hexdisp_mapped = true;
	}
	hexdisp_update();

	// ACRTC-3 video card (configuration switch; taking it out again needs
	// a restart of MAME).  Like the Hex Display, it decodes A16-A23 and
	// the register-select lines only.  Not fitted: both pages keep their
	// bus error.
	if (BIT(m_config->read(), 8) && !m_acrtc_mapped)
	{
		space.install_readwrite_handler(ACRTC_BASE, ACRTC_BASE + 3, 0, 0xef00fffc, 0,
				read16sm_delegate(*m_acrtc, FUNC(hd63484_device::read16)),
				write16sm_delegate(*m_acrtc, FUNC(hd63484_device::write16)));
		space.install_readwrite_handler(RAMDAC_BASE, RAMDAC_BASE + 7, 0, 0xef00fff8, 0,
				read8sm_delegate(*this, FUNC(sbc3_state::dac_r)),
				write8sm_delegate(*this, FUNC(sbc3_state::dac_w)), 0x00ff00ff);
		m_acrtc_mapped = true;
	}
	logerror("ACRTC-3: %s\n", m_acrtc_mapped ? "fitted" : "not fitted");

	// DUART inputs IP0-IP5 are jumpers: pulled up, and grounded when the
	// jumper is fitted.  The monitor reads them at reset (IP2 fitted
	// selects 230400 baud, IP4 open skips the ROM checksum).  IP6 is
	// unused and reads high.
	const u8 links = m_links->read();
	m_duart->ip0_w(BIT(links, 0) ? 0 : 1);
	m_duart->ip1_w(BIT(links, 1) ? 0 : 1);
	m_duart->ip2_w(BIT(links, 2) ? 0 : 1);
	m_duart->ip3_w(BIT(links, 3) ? 0 : 1);
	m_duart->ip4_w(BIT(links, 4) ? 0 : 1);
	m_duart->ip5_w(BIT(links, 5) ? 0 : 1);
	m_duart->ip6_w(1);

	// The PI/T resets port C to inputs (both I2C lines float high) and
	// TCR to 0, so PC3 floats high and IRQ1 is inactive.
	m_pcddr = 0;
	m_pcdr = 0;
	m_tcr = 0;
	i2c_update();
	pit_irq_update();

	m_overlay_tap.remove();
	m_overlay_tap = space.install_read_tap(
			0xc00000, 0xffffff,
			"rom_overlay_off",
			[this] (offs_t offset, u32 &data, u32 mem_mask)
			{
				if (!machine().side_effects_disabled())
				{
					m_overlay_tap.remove();
					m_maincpu->space(AS_PROGRAM).install_ram(0x000000, 0x000007, m_ram->pointer());
				}
			},
			&m_overlay_tap);
}

static INPUT_PORTS_START( sbc3 )
	PORT_START("CONFIG")
	PORT_CONFNAME(0x01, 0x00, "CF INTRQ wired to IPL 4")
	PORT_CONFSETTING(   0x00, DEF_STR( No ))
	PORT_CONFSETTING(   0x01, DEF_STR( Yes ))
	PORT_CONFNAME(0x02, 0x02, "RAM bank 1 at $10000000")
	PORT_CONFSETTING(   0x00, "Empty")
	PORT_CONFSETTING(   0x02, "8 MB")
	PORT_CONFNAME(0x04, 0x04, "Hex Display board at $AB0000")
	PORT_CONFSETTING(   0x00, "Not fitted")
	PORT_CONFSETTING(   0x04, "Fitted")
	PORT_CONFNAME(0x40, 0x00, "CF /CS1 on A4 (alternate status at $AE001C)")
	PORT_CONFSETTING(   0x00, DEF_STR( No ))
	PORT_CONFSETTING(   0x40, DEF_STR( Yes ))
	PORT_CONFNAME(0x80, 0x00, "FPU")
	PORT_CONFSETTING(   0x00, "None")
	PORT_CONFSETTING(   0x80, "MC68882")
	PORT_CONFNAME(0x100, 0x000, "ACRTC-3 video card at $AA0000")
	PORT_CONFSETTING(    0x000, "Not fitted")
	PORT_CONFSETTING(    0x100, "Fitted")
	PORT_CONFNAME(0x30, 0x00, "CPU clock")
	PORT_CONFSETTING(   0x10, "25 MHz")
	PORT_CONFSETTING(   0x20, "33 MHz")
	PORT_CONFSETTING(   0x00, "40 MHz")
	PORT_CONFSETTING(   0x30, "50 MHz")

	// Jumpers on DUART IP0-IP5: fitted = input grounded.  Changes take
	// effect at the next reset.
	PORT_START("LINKS")
	PORT_CONFNAME(0x01, 0x01, "Jumper IP0")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x01, "Fitted")
	PORT_CONFNAME(0x02, 0x02, "Jumper IP1")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x02, "Fitted")
	PORT_CONFNAME(0x04, 0x04, "Jumper IP2 (fitted: 230400 baud)")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x04, "Fitted")
        PORT_CONFNAME(0x08, 0x00, "Jumper IP3 (fitted: auto-boot CP/M on video)")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x08, "Fitted")
	PORT_CONFNAME(0x10, 0x00, "Jumper IP4 (fitted: ROM checksum at reset)")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x10, "Fitted")
	PORT_CONFNAME(0x20, 0x00, "Jumper IP5")
	PORT_CONFSETTING(   0x00, "Open")
	PORT_CONFSETTING(   0x20, "Fitted")
INPUT_PORTS_END

// Default terminal settings: 9600 8N1, as the SBC3 kernel console uses.
static DEVICE_INPUT_DEFAULTS_START( terminal )
	DEVICE_INPUT_DEFAULTS( "RS232_RXBAUD", 0xff, RS232_BAUD_9600 )
	DEVICE_INPUT_DEFAULTS( "RS232_TXBAUD", 0xff, RS232_BAUD_9600 )
	DEVICE_INPUT_DEFAULTS( "RS232_DATABITS", 0xff, RS232_DATABITS_8 )
	DEVICE_INPUT_DEFAULTS( "RS232_PARITY", 0xff, RS232_PARITY_NONE )
	DEVICE_INPUT_DEFAULTS( "RS232_STOPBITS", 0xff, RS232_STOPBITS_1 )
DEVICE_INPUT_DEFAULTS_END

// A serial keyboard on SER2 (the console's input when Mega-DOS has it on
// the ACRTC-3's screen): 230400 baud, as Mega-DOS sets channel B.
static DEVICE_INPUT_DEFAULTS_START( keyboard )
	DEVICE_INPUT_DEFAULTS( "RS232_TXBAUD", 0xff, RS232_BAUD_230400 )
	DEVICE_INPUT_DEFAULTS( "RS232_DATABITS", 0xff, RS232_DATABITS_8 )
	DEVICE_INPUT_DEFAULTS( "RS232_PARITY", 0xff, RS232_PARITY_NONE )
	DEVICE_INPUT_DEFAULTS( "RS232_STOPBITS", 0xff, RS232_STOPBITS_1 )
DEVICE_INPUT_DEFAULTS_END

void sbc3_state::sbc3(machine_config &config)
{
	M68030(config, m_maincpu, 40_MHz_XTAL);
	m_maincpu->set_addrmap(AS_PROGRAM, &sbc3_state::mem_map);
	m_maincpu->set_addrmap(m68000_base_device::AS_CPU_SPACE, &sbc3_state::cpu_space_map);
	m_maincpu->set_fpu_enable(false);       // MC68882 socket empty unless
	m_maincpu->set_fpu_68882(true);         // the configuration switch says so

	RAM(config, m_ram).set_default_size("8M").set_extra_options("4M");

	XR68C681(config, m_duart, 7.3728_MHz_XTAL);
	m_duart->irq_cb().set_inputline(m_maincpu, M68K_IRQ_2);
	m_duart->a_tx_cb().set("rs232a", FUNC(rs232_port_device::write_txd));
	m_duart->b_tx_cb().set("rs232b", FUNC(rs232_port_device::write_txd));

	rs232_port_device &rs232a(RS232_PORT(config, "rs232a", default_rs232_devices, "terminal"));
	rs232a.rxd_handler().set(m_duart, FUNC(xr68c681_device::rx_a_w));
	rs232a.set_option_device_input_defaults("terminal", DEVICE_INPUT_DEFAULTS_NAME(terminal));
	rs232a.set_option_device_input_defaults("null_modem", DEVICE_INPUT_DEFAULTS_NAME(terminal));

	rs232_port_device &rs232b(RS232_PORT(config, "rs232b", sbc3_rs232_devices, nullptr));
	rs232b.rxd_handler().set(m_duart, FUNC(xr68c681_device::rx_b_w));
	rs232b.set_option_device_input_defaults("keyboard", DEVICE_INPUT_DEFAULTS_NAME(keyboard));

	PIT68230(config, m_pit, 10_MHz_XTAL);
	m_pit->timer_irq_callback().set(FUNC(sbc3_state::pit_tirq_w));
	m_pit->pc_in_callback().set(FUNC(sbc3_state::pit_pc_r));

	I2C_DS1307(config, m_rtc);
	m_rtc->sda_callback().set([this] (int state) { m_rtc_sda = state; });

	ATA_INTERFACE(config, m_ata).options(ata_devices, "cf", nullptr, true);
	m_ata->irq_handler().set(FUNC(sbc3_state::cf_irq_w));

	// ACRTC-3 video card (mapped at reset if the configuration switch
	// says it's fitted).  The ACRTC sets the screen's timing itself; this
	// is VGA 640x480 until it does.
	SCREEN(config, m_screen);
	m_screen->set_raw(25.175_MHz_XTAL, 800, 120, 760, 525, 32, 512);
	m_screen->set_screen_update(FUNC(sbc3_state::screen_update));

	HD63484(config, m_acrtc, 25.175_MHz_XTAL / 4);
	m_acrtc->set_screen(m_screen);
	m_acrtc->set_addrmap(0, &sbc3_state::acrtc_vram_map);

	config.set_default_layout(layout_sbc3);

	QUICKLOAD(config, "quickload", "elf,bin,netbsd", attotime::from_msec(500)).set_load_callback(FUNC(sbc3_state::quickload_cb));
}

ROM_START( sbc3 )
	ROM_REGION32_BE(0x400000, "rom", ROMREGION_ERASEFF)
	// Your monitor ROM image; it may be smaller than 4 MB.  Without
	// one, use -quik to start a program directly.
	ROM_LOAD( "sbc3.bin", 0x000000, 0x400000, NO_DUMP )
ROM_END

} // anonymous namespace


//    YEAR  NAME  PARENT  COMPAT  MACHINE  INPUT  CLASS       INIT        COMPANY      FULLNAME                       FLAGS
COMP( 2026, sbc3, 0,      0,      sbc3,    sbc3,  sbc3_state, empty_init, "homebrew",  "SBC3 (68030 single-board computer)", MACHINE_NO_SOUND_HW )
