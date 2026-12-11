#include "modbus_frame.h"
#include "modbus_crc.h"
#include <string.h>

// Dinh nghia suc chua toi da cua ring buffer nhan la 512 byte
#define RX_RING_CAP 512U

// Gioi han pham vi la trong file modbus_frame.c voi dia chi Slave Modbus mac dinh la 0x01
static uint8_t  s_slave_addr = 0x01U;

// Nguong thoi gian im lang cau hinh 5ms
// K ci byte nao toi trong khoang thi thi coi la ket thuc
static uint16_t s_silent_cfg_ms = 5U;

// Bo dem nguoc thoi gian im lang 
// Moi khi nhan dc byte moi se nap lai bang "s_silent_cnt_ms" va giam dan moi 1ms trong Modbus_frame_TickMs()
static volatile uint16_t s_silent_cnt_ms = 0U;

// Co bao trang thai 
// 1U: da het khoang lang va co data trong bufer cho Modbus_Frame_poll() lay ra kiem tra
// 0U: chua co hoac da xu ly xong
static volatile uint8_t  s_frame_ready = 0U;

// Mang luu cac byte UART nhan duocj theo FIFO
static uint8_t  s_ring_buf[RX_RING_CAP];

// Chi so vi tri ghi byte tiep theo vao buffer
static volatile uint16_t s_head = 0U;

// Chi so vi tri doc byte tiep theo ra khoi buffer
static volatile uint16_t s_tail = 0U;


// Tinh so byte dang co san(chua doc) trong ring buffer
static uint16_t ring_count(void) {
    if (s_head >= s_tail) {
        return (uint16_t)(s_head - s_tail);
    }
    return (uint16_t)(RX_RING_CAP - s_tail + s_head);
}

// Dua 1byte b vao buffer
static void ring_push(uint8_t b) {
	// Tinh o nexxt bang phep chia du voi RX_RING_CAP de tao vong tron
    uint16_t next = (uint16_t)((s_head + 1U) % RX_RING_CAP);
	
	// Kiem tra de xac dinh buffer day va buffer rong
	// Neu chua day thi ghi b vao "s_ring_buf[s_head]" + cap nhat s_head
	// Neu day thi bo qua va k ghi de
    if (next != s_tail) {
        s_ring_buf[s_head] = b;
        s_head = next;
    }
}

// Lay 1 byte ra khoi buffer cu theo thu tu FIFO
//doc s_ring_buf[s_tail], tang s_tail theo vong tron % RX_RING_CAP, roi tra ve b.

//Neu buffer rong: tra ve 0U.
static uint8_t ring_pop(void) {
    uint8_t b = 0U;
    if (s_tail != s_head) {
        b = s_ring_buf[s_tail];
        s_tail = (uint16_t)((s_tail + 1U) % RX_RING_CAP);
    }
    return b;
}

// Khoi tao, doi dia chi va tiep nhan du lieu Rx
void Modbus_Frame_Init(uint8_t slave_addr, uint16_t silent_timeout_ms) {
	// Gan dia chi slave
    s_slave_addr = slave_addr;
	// ep s_silent_cfg_ms toi thieu la 2U neu ng dung truyen so nho hon 2
	// tranh timeout qua ngan gay cat khung som do sai so tick 1ms
    s_silent_cfg_ms = (silent_timeout_ms < 2U) ? 2U : silent_timeout_ms;
	//Reset bo dem, co s_frame_ready và hai con tro s_head, s_tail ve 0.
    s_silent_cnt_ms = 0U;
    s_frame_ready = 0U;
    s_head = 0U;
    s_tail = 0U;
}

//Cap nhat lai dia chi Slave khi dang chay
void Modbus_Frame_SetSlaveAddr(uint8_t slave_addr) {
    s_slave_addr = slave_addr;
}

// Goi khi nhan dc 1 byte (tu callback ngat UART)
// Day byte vao ring buffer va nap lai bo dem s_silent_cnt_ms ve gia tri cau hinh
void Modbus_Frame_OnRxByte(uint8_t byte) {
    ring_push(byte);
    s_silent_cnt_ms = s_silent_cfg_ms;
}

// Kiem tra con tro hop le va len >0U 
// Day lan luot tung byte vao ring buffer roi nap lai s_silent_cnt_ms
void Modbus_Frame_OnRxBuffer(const uint8_t *buf, uint16_t len) {
    if ((buf == NULL) || (len == 0U)) {
        return;
    }
    for (uint16_t i = 0U; i < len; i++) {
        ring_push(buf[i]);
    }
    s_silent_cnt_ms = s_silent_cfg_ms;
}

// Bo dem thoi gian im lang: can duocj goi dinh ky moi 1ms
void Modbus_Frame_TickMs(void) {
    if (s_silent_cnt_ms > 0U) { // giam di 1 
        s_silent_cnt_ms--;
        if (s_silent_cnt_ms == 0U) { // 
            if (ring_count() > 0U) {
                s_frame_ready = 1U;
            }
        }
    }
}

// Trich xuat va kiem tra khung
uint8_t Modbus_Frame_Poll(Modbus_Frame_t *out_frame) {
	// Khai bao mang tam raw chua toi da 1 khung modbus RTU va bien dem so byte raw_len
    uint8_t raw[MODBUS_RTU_MAX_FRAME_LEN];
    uint16_t raw_len = 0U;

	// COn tro dich out_frame la null hoac s_frame_ready chua bat (0U) 
	// Tra ve 0U (chua co khung hop le)
    if ((out_frame == NULL) || (s_frame_ready == 0U)) {
        return 0U;
    }
	// xoa co s_frame_ready 
    s_frame_ready = 0U;
		
	// Rut cac byte thua trong ring buffer 
    while (ring_count() > 0U) {
        uint8_t b = ring_pop();
        if (raw_len < MODBUS_RTU_MAX_FRAME_LEN) {
            raw[raw_len++] = b;
        }
    }

    /* Kiem tra do dai khung hop le (toi thieu 4 byte, toi da 256 byte) */
    if ((raw_len < MODBUS_RTU_MIN_FRAME_LEN) || (raw_len > MODBUS_RTU_MAX_FRAME_LEN)) {
        return 0U;
    }

    /* Kiem tra dia chi Slave hoac Broadcast */
    uint8_t addr = raw[0];
    uint8_t is_bcast = (addr == MODBUS_BROADCAST_ADDR) ? 1U : 0U;
    if ((addr != s_slave_addr) && (is_bcast == 0U)) {
        return 0U;
    }

    /* Kiem tra CRC-16 trên toàn bo khung */
    if (Modbus_CRC16_Check(raw, raw_len) == 0U) {
        return 0U;
    }

    out_frame->addr = addr;
    out_frame->is_broadcast = is_bcast;
    out_frame->pdu_len = (uint16_t)(raw_len - 3U); /* B? Addr (1B) và CRC (2B) */
    memcpy(out_frame->pdu, &raw[1], out_frame->pdu_len);

    return 1U;
}