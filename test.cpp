#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>
#include <linux/gpio.h>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <cstdio>
#include <chrono>
#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <random>
#include <unordered_map>
#include <csignal>
#include <poll.h>
#include "cc1101_defines.hpp"

#define PACKET_SIZE 64
#define PACKET_HEADER_SIZE 4
#define CRC_BYTES 2
#define PACKET_MAX_DATA_SIZE PACKET_SIZE - PACKET_HEADER_SIZE
#define INTER_FRAME_DELAY_MS 5
#define PACKET_RETRANSMISSION_ATTEMPTS 10
#define MAX_CCA_ATTEMPTS 10

#define PACKET_DATA 1 << 0
#define PACKET_ACK  1 << 1
#define PACKET_SYN 1 << 2
#define PACKET_FRAGMENT 1 << 3
#define PACKET_SYN_ACK PACKET_ACK | PACKET_SYN

#define STATUS_MASK        0b01110000
#define STATUS_RX_OVERFLOW 0b01100000
#define STATUS_TX_OVERFLOW 0b01110000
#define STATUS_TX          0b00100000
#define STATUS_RX          0b00010000

bool stop = false;

struct cc1101_packet_flags_t {
    uint8_t DATA:1;
    uint8_t ACK:1;
    uint8_t SYN:1;
    uint8_t FRAGMENT:1;
    uint8_t reserved:4; //MUST be all zeros otherwise may not be detected as a valid flag
};

struct __attribute__((packed)) cc1101_packet_t {
    //Packet header
    uint8_t packet_len;
    uint8_t dest_address;
    uint8_t source_address;

    union {
        cc1101_packet_flags_t flags;
        uint8_t raw_flags;
    };

    uint8_t sequence_number;

    //Packet data
    uint8_t data[PACKET_SIZE - PACKET_HEADER_SIZE - 1];
};

enum cc1101_packet_states_t {
    waiting_for_tx,
    waiting_for_ack,
    waiting_for_tx_retry
};

struct cc1101_packet_state_t {
    cc1101_packet_t packet;
    cc1101_packet_states_t transmission_state;
    uint8_t attempt;
    std::chrono::_V2::steady_clock::time_point last_attempt_time;

    cc1101_packet_state_t(cc1101_packet_t &packet) : packet(std::move(packet)), transmission_state(waiting_for_tx), attempt(0) { }
};

struct cc1101_handle_t {
    int spi_fd, gpio_fd, GDO0_fd, GDO2_fd, CS_fd;
    volatile bool operation_rdy, listen_for_connection;
    uint8_t current_seq;
    uint8_t radio_address;

    //Queue for packets (and their transmission states) waiting to be transmitted
    std::deque<cc1101_packet_state_t> packet_tx;

    //Queue for packets waiting to be received by user
    std::queue<cc1101_packet_t>       packet_rx; 
    
    //Thread handlers for rx/tx task and ISR handler
    std::thread                       handle_task, isr_task;
    //Synchronization primitives
    std::mutex                        packet_tx_mut, packet_rx_mut, op_mut;
    std::condition_variable           op_cv, packet_rx_cv;
};

static int cc1101_init_spi(cc1101_handle_t &dev) {
    const char* dev_name = "/dev/spidev0.0";
    int fd = open(dev_name, O_RDWR);
    if (fd < 0) { 
        perror("open"); 
        return -1; 
    }
    
    uint8_t mode = SPI_MODE_0;
    uint8_t bits = 8;
    uint32_t speed_hz = 4'000'000;
    if (ioctl(fd, SPI_IOC_WR_MODE, &mode) == -1)  { 
        close(fd);
        return -1;
    }
    
    if (ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) == -1) { 
        close(fd);
        return -1;
    }
    
    if (ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) == -1) {
        close(fd);
        return -1;
    }
    
    struct gpio_v2_line_request CS_req;
    memset(&CS_req, 0, sizeof(CS_req));
    strncpy(CS_req.consumer, "CC1101_DRIVER_SPI_CS", sizeof(CS_req.consumer) - 1);

    CS_req.num_lines = 1;
    CS_req.offsets[0] = CS_GPIO;
    CS_req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED;

    CS_req.config.num_attrs = 1;
    CS_req.config.attrs[0].attr.id     = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    CS_req.config.attrs[0].attr.values = 0x1;
    CS_req.config.attrs[0].mask        = 0x1;

    if (ioctl(dev.gpio_fd, GPIO_V2_GET_LINE_IOCTL, &CS_req) == -1) {
        perror("GPIO_GET_LINEEVENT_IOCTL");

        close(fd);
        close(dev.gpio_fd);

        return -1;
    }

    dev.CS_fd   = CS_req.fd;
    dev.spi_fd = fd;

    return 0;
}

static inline void delay_us(const uint32_t us) {
    std::this_thread::sleep_for(std::chrono::nanoseconds(us));
}

static inline void cs_high(const cc1101_handle_t &dev) {
    const gpio_v2_line_values v = { .bits = 0x1, .mask = 0x1 };
    ioctl(dev.CS_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v);
}

static bool read_pin(const int pin_fd) {
    gpio_v2_line_values v = { .bits = 0, .mask = 0x1 };
    if(ioctl(pin_fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &v) < 0) {
        perror("GPIO_V2_GET_LINE_IOCTL");
        throw;
    }
       
    return v.bits;
}

static inline void cs_low(const cc1101_handle_t &dev) {
    const gpio_v2_line_values v = { .bits = 0x0, .mask = 0x1 };
    ioctl(dev.CS_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v);
}

static int xfer(const cc1101_handle_t &dev, const uint8_t* tx, uint8_t* rx, size_t n) {
    spi_ioc_transfer tr{};
    tr.tx_buf = (unsigned long)tx;
    tr.rx_buf = (unsigned long)rx;
    tr.len = n;

    cs_low(dev);
    delay_us(50);

    if (ioctl(dev.spi_fd, SPI_IOC_MESSAGE(1), &tr) < 1) { 
        return -1; 
    }

    delay_us(50);
    cs_high(dev);

    return 0;
}

static int xfer_keep_cs_start(const cc1101_handle_t &dev, const uint8_t* tx, uint8_t* rx, size_t n) {
    spi_ioc_transfer tr{};
    tr.tx_buf = (unsigned long)tx;
    tr.rx_buf = (unsigned long)rx;
    tr.len = n;

    cs_low(dev);
    delay_us(50);

    if (ioctl(dev.spi_fd, SPI_IOC_MESSAGE(1), &tr) < 1) { 
        return -1; 
    }

    return 0;
}

static int xfer_keep_cs_end(const cc1101_handle_t &dev, const uint8_t* tx, uint8_t* rx, size_t n) {
    spi_ioc_transfer tr{};
    tr.tx_buf = (unsigned long)tx;
    tr.rx_buf = (unsigned long)rx;
    tr.len = n;

    if (ioctl(dev.spi_fd, SPI_IOC_MESSAGE(1), &tr) < 1) { 
        return -1; 
    }

    delay_us(150);
    cs_high(dev);

    return 0;
}

static inline uint8_t cc1101_strobe(const cc1101_handle_t &dev, const uint8_t cmd, uint8_t &out_status) {
    return xfer(dev, &cmd, &out_status, 1);
}

static inline uint8_t cc1101_strobe(const cc1101_handle_t &dev, const uint8_t cmd) {
    return xfer(dev, &cmd, NULL, 1);
}

static uint8_t cc1101_read_reg(const cc1101_handle_t &dev, const uint8_t addr, uint8_t &out_value) {
    const uint8_t tx[2] = { (uint8_t)(addr | CC1101_READ_SINGLE), 0x00 };
    uint8_t rx[2] = { 0 };

    if(xfer(dev, tx, rx, 2) < 0) {
        return -1;
    }

    out_value = rx[1];
    return 1;
}

static int cc1101_write_reg(const cc1101_handle_t &dev, const uint8_t addr, const uint8_t val) {
    const uint8_t tx[2] = { addr, val };
    uint8_t rx[2] = { 0 };

    return xfer(dev, tx, rx, 2);
}

static int cc1101_write_reg_check(const cc1101_handle_t &dev, const uint8_t addr, const uint8_t val) {
    if(cc1101_write_reg(dev, addr, val) < 0) [[unlikely]] {
        return -1;
    }

    uint8_t out_val = 0;
    if(cc1101_read_reg(dev, addr, out_val) < 0) [[unlikely]] {
        return -1;
    }

    if(out_val != val) [[unlikely]] {
        return -1;
    }

    return 0;
}

static int cc1101_write_reg_burst(const cc1101_handle_t &dev, uint8_t addr, const uint8_t *values, const uint32_t len) {
    //Initiate burst write and keep CS low
    addr |= CC1101_WRITE_BURST;
    if(xfer_keep_cs_start(dev, &addr, NULL, 1)) [[unlikely]] {
        return -1;
    }

    //Send all data
    const int res = xfer_keep_cs_end(dev, values, NULL, len);
    return res;
}

static int cc1101_read_reg_burst(const cc1101_handle_t &dev, uint8_t addr, uint8_t *values, const uint32_t len) {
    //Set read register address and keep CS low
    addr |= CC1101_READ_BURST;
    if(xfer_keep_cs_start(dev, &addr, NULL, 1) < 0) [[unlikely]] {
        return -1;
    }

    //Receive the data
    const int res = xfer_keep_cs_end(dev, NULL, values, len);

    return res;
}

static int cc1101_write_reg_burst_check(const cc1101_handle_t &dev, const uint8_t addr, const uint8_t *values, const uint32_t len) {
    //Write data
    if(cc1101_write_reg_burst(dev, addr, values, len) < 0) [[unlikely]] {
        return -1;
    }

    //Retrieve them and check for equality
    uint8_t *tmp_buff = new uint8_t[len] { 0 };
    if(cc1101_read_reg_burst(dev, addr, tmp_buff, len) < 0) [[unlikely]] {
        delete[] tmp_buff;
        return -1;
    }

    const int diff = std::memcmp(values, tmp_buff, len);

    delete[] tmp_buff;
    return diff == 0;
}

static bool cc1101_set_rx(const cc1101_handle_t &dev) {
    uint8_t out_status = 0;
    if(cc1101_strobe(dev, CC1101_SRX, out_status) < 0) [[unlikely]] {
        return false;
    }

    delay_us(50);
    if(cc1101_strobe(dev, CC1101_SNOP, out_status) < 0) [[unlikely]] {
        return false;
    }

    return (out_status & STATUS_MASK) == STATUS_RX;
}

static bool cc1101_set_tx(const cc1101_handle_t &dev) {
    uint8_t out_status = 0;
    if(cc1101_strobe(dev, CC1101_STX, out_status) < 0) [[unlikely]] {
        return 0;
    }

    delay_us(50);
    if(cc1101_strobe(dev, CC1101_SNOP, out_status) < 0) [[unlikely]] {
        return 0;
    }

    return (out_status & STATUS_MASK) == STATUS_TX;
}

static bool cc1101_set_idle(const cc1101_handle_t &dev) {
    uint8_t out_status = 0;
    cc1101_strobe(dev, CC1101_SIDLE, out_status);

    delay_us(50);
    if(cc1101_strobe(dev, CC1101_SNOP, out_status) < 0) [[unlikely]] {
        return 0;
    }
    
    return (out_status & STATUS_MASK) != 0b00000000;
}

int cc1101_set_addr(cc1101_handle_t &dev, const uint8_t addr) {
    dev.radio_address = addr;
    return cc1101_write_reg_check(dev, CC1101_ADDR, addr);
}

int cc1101_get_addr(const cc1101_handle_t &dev, uint8_t &radio_addr) {
    return cc1101_read_reg(dev, CC1101_ADDR, radio_addr);
}

int cc1101_set_channel(const cc1101_handle_t &dev, const uint8_t channel) {
    return cc1101_write_reg_check(dev, CC1101_CHANNR, channel);
}

int cc1101_get_channel(const cc1101_handle_t &dev, uint8_t &channel) {
    return cc1101_read_reg(dev, CC1101_CHANNR, channel);
}

int cc1101_set_sleep_mode(const cc1101_handle_t &dev) {
    return cc1101_strobe(dev, CC1101_SPWD);
}

static inline int cc1101_fifo_write(const cc1101_handle_t &dev, const uint8_t *data, const uint32_t len) {
    return cc1101_write_reg_burst(dev, CC1101_FIFO, data, len);
}

static inline int cc1101_fifo_read(const cc1101_handle_t &dev, uint8_t *data, const uint32_t len) {
    return cc1101_read_reg_burst(dev, CC1101_FIFO, data, len);
}

static int cc1101_check_presense(const cc1101_handle_t &dev) {
    uint8_t res = 0;
    if(cc1101_read_reg(dev, CC1101_VERSION, res) < 0) [[unlikely]] {
        return -1;
    }

    if(res != 20) { //Version should always be 20
        return -1;
    }

    return 0;
}

static int cc1101_reset(const cc1101_handle_t &dev) {
    cs_high(dev);
    delay_us(10);

    cs_low(dev);
    delay_us(10);

    cs_high(dev);
    delay_us(50);

    uint8_t out_state = 0;
    int res = cc1101_strobe(dev, CC1101_SRES, out_state);
    if(res < 0) {
        return -1;
    }

    delay_us(500);

    out_state = 0;
    res = cc1101_strobe(dev, CC1101_SIDLE, out_state);
    if(res < 0 || out_state != 15) {
        return -1;
    }

    out_state = 0;
    res = cc1101_strobe(dev, CC1101_SFRX, out_state);
    if(res < 0 || out_state != 15) {
        return -1;
    }

    out_state = 0;
    res = cc1101_strobe(dev, CC1101_SFTX, out_state);
    if(res < 0 || out_state != 15) {
        return -1;
    }

    out_state = 0;
    cc1101_read_reg(dev, CC1101_RXBYTES, out_state);
    if(out_state != 0) {
        return -1;
    }

    out_state = 0;
    cc1101_read_reg(dev, CC1101_TXBYTES, out_state);
    if(out_state != 0) {
        return -1;
    }

    return 0;
}

static int cc1101_config(cc1101_handle_t &dev) {
    for (uint32_t i = 0; i < sizeof(preferredSettings) / sizeof(registerSetting_t); i++) {
        const uint8_t reg = preferredSettings[i].register_addr;
        const uint8_t val = preferredSettings[i].value;
        
        if(cc1101_write_reg_check(dev, reg, val) < 0) {
            std::cout << "Register write failed! ADDR:" << reg << "VAL:" << val << std::endl;
            return -1;
        }
    }

    //Write patable
    const uint8_t pa_table[] = PA_TABLE;
    if(cc1101_write_reg_burst_check(dev, CC1101_PATABLE, pa_table, sizeof(pa_table)) < 0) {
        std::cout << "PA table burst write failed!" << std::endl;
        return -1;
    }

    return 0;
}

enum c1101_err_t {
    receive_fail,
    receive_ok,
    transmit_failed,
    transmit_failed_cca,
    transmit_ok
};

static uint8_t cc1101_get_status(const cc1101_handle_t &dev) {
    uint8_t out_result = 0;
    cc1101_strobe(dev, CC1101_SNOP, out_result);

    return out_result & STATUS_MASK;
}

static bool cc1101_check_crc_ok(const cc1101_handle_t &dev) {
    //cc1101_write_reg(dev, CC1101_IOCFG2, 0x07); //Asserts when last packet CRC was ok

    return read_pin(dev.GDO2_fd);
}

static c1101_err_t receive_packet(const cc1101_handle_t &dev, cc1101_packet_t &out_packet) {
    uint8_t out_status = 0;
    cc1101_read_reg(dev, CC1101_RXBYTES, out_status);
    if(out_status == 0) {
        return receive_fail;
    }

    //Read packet header
    if(cc1101_fifo_read(dev, (uint8_t*) &out_packet, PACKET_HEADER_SIZE + 1) < 0) [[unlikely]] { //Packet len + dest address + source address + flags
        return receive_fail;
    }

    out_packet.packet_len -= PACKET_HEADER_SIZE;

    if(out_packet.packet_len == 0) { 
        return receive_ok;
    }

    if(out_packet.packet_len > PACKET_MAX_DATA_SIZE) [[unlikely]] {
        return receive_fail;
    }

    //Get actual packet data
    if(cc1101_fifo_read(dev, ((uint8_t*) &out_packet) + PACKET_HEADER_SIZE + 1, out_packet.packet_len) < 0) [[unlikely]] { //Packet data
        return receive_fail;
    }

    return receive_ok;
}

static void assemble_ack_packet(cc1101_packet_t &packet, const uint8_t dest_addr, const uint8_t source_addr, const uint8_t seq) {
    packet.packet_len = PACKET_HEADER_SIZE; //flags only
    packet.dest_address = dest_addr;
    packet.source_address = source_addr;
    packet.flags.ACK = 1;
    packet.flags.DATA = 0;
    packet.flags.SYN = 0;
    packet.flags.FRAGMENT = 0;
    packet.sequence_number = seq;
    packet.flags.reserved = 0;
}

static void cc1101_wait_for_eop(cc1101_handle_t &dev, std::unique_lock<std::mutex> &op_lk) {
    dev.op_cv.wait(op_lk, [&] { return dev.operation_rdy; });
    dev.operation_rdy = false;
}

static void cc1101_recover_radio(const cc1101_handle_t &dev) {
    uint8_t status = cc1101_get_status(dev);
    
    switch (status & STATUS_MASK)
    {
        case STATUS_RX_OVERFLOW:
            cc1101_strobe(dev, CC1101_SIDLE);
            delay_us(100);
            cc1101_strobe(dev, CC1101_SFRX);
            delay_us(100);
            cc1101_strobe(dev, CC1101_SRX, status);
            delay_us(100);

            std::cout << "RX overflow detected" << std::endl;
            break;
        case STATUS_TX_OVERFLOW:
            cc1101_strobe(dev, CC1101_SIDLE);
            delay_us(100);
            cc1101_strobe(dev, CC1101_SFTX);
            delay_us(100);
            cc1101_strobe(dev, CC1101_SRX);
            delay_us(100);
            std::cout << "TX underflow detected" << std::endl;
        default:
            break;
    }
}

static c1101_err_t transmit_packet(cc1101_handle_t &dev, std::unique_lock<std::mutex> &op_lk, const cc1101_packet_t &packet) {
    if(!cc1101_set_tx(dev)) {
        return transmit_failed_cca;
    }

    if(cc1101_write_reg_burst(dev, CC1101_FIFO, (const uint8_t*) &packet, packet.packet_len + 1) < 0) [[unlikely]] {
        return transmit_failed;
    }   
    
    cc1101_wait_for_eop(dev, op_lk);
    return transmit_ok;
}

static inline bool is_packet_timeout(const cc1101_packet_state_t &packet_state) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - packet_state.last_attempt_time).count() > (30 * packet_state.attempt + rand() % 32);
}

static inline bool is_packet_ready_for_transmit(const cc1101_packet_state_t &packet_state) {
    return (packet_state.transmission_state == waiting_for_tx || is_packet_timeout(packet_state));
}

static void pop_packet(cc1101_handle_t &dev) {
    dev.packet_tx_mut.lock();
    dev.packet_tx.pop_back();
    dev.packet_tx_mut.unlock();
}

static void cc1101_rx_tx_task(cc1101_handle_t &dev) {
    cc1101_packet_t packet;

    uint8_t current_sequence = 0;
    while(!stop) {
        //Wait for available operation to appear
        std::unique_lock operation_lock(dev.op_mut);
        if(!dev.op_cv.wait_for(operation_lock, std::chrono::milliseconds(15), [&] { return dev.operation_rdy || (!dev.packet_tx.empty()) || stop; })) {
            continue;
        }

        if(dev.operation_rdy) {
            dev.operation_rdy = false;

            if(!cc1101_check_crc_ok(dev)) {
                //We have the RX FIFO autoflush enabled so no action is required
                std::cout << "CRC fail" << std::endl;
                continue;
            }

            if(receive_packet(dev, packet) != receive_ok) {
                cc1101_recover_radio(dev);
                continue;
            }

            switch(packet.raw_flags) {            
                case PACKET_SYN:
                    current_sequence = 0;
                break;
                case PACKET_ACK: {
                    if(dev.packet_tx.empty()) {
                        continue;
                    }

                    const auto &packet_tx_state = dev.packet_tx.front();
                    if(packet_tx_state.transmission_state == waiting_for_tx || 
                    packet.sequence_number != packet_tx_state.packet.sequence_number) [[unlikely]] 
                    {
                        std::cout << "Invalid ACK" << std::endl;
                        continue;
                    }

                    //std::cout << "ACK received " << (int) packet.sequence_number << " " << (char*) packet.data << std::endl;

                    //Packet transmission completed
                    pop_packet(dev);
                    break;
                }
                
                case PACKET_DATA:
                    //if sequence number does not match the other side probably never received our ACK and initiated retransmit
                    //so we only send back ACK again
                    if(packet.sequence_number == current_sequence) {
                        //Deliver packet to the app
                        dev.packet_rx_mut.lock();
                        dev.packet_rx.push(packet);
                        dev.packet_rx_mut.unlock();
                        dev.packet_rx_cv.notify_all();

                        //change expected sequence number
                        current_sequence++;
                    }    
                
                    assemble_ack_packet(packet, packet.source_address, packet.dest_address, packet.sequence_number);
                
                    dev.packet_tx.push_front(std::move(cc1101_packet_state_t(packet)));

                    //Transmit ACK packet
                    // if(transmit_packet(dev, operation_lock, packet) != transmit_ok) {
                    //     cc1101_recover_radio(dev);
                    // }

                    //std::cout << "ACK send " << (int)packet.sequence_number << std::endl << std::endl;
                break;

                default:
                    std::cout << "Invalid packet flags" << std::endl;
                break;
            }
        } 
        else if(!dev.packet_tx.empty()) {
            auto &packet_tx_state = dev.packet_tx.front();
            if(!is_packet_ready_for_transmit(packet_tx_state)) {
                continue;
            }

            packet_tx_state.attempt++;
            packet_tx_state.last_attempt_time = std::chrono::steady_clock::now();

            const auto transmit_result = transmit_packet(dev, operation_lock, packet_tx_state.packet);
            if(transmit_result != transmit_ok) {
                if(transmit_result == transmit_failed)
                    cc1101_recover_radio(dev);

                packet_tx_state.transmission_state = waiting_for_tx;
                continue;
            }
            
            if(packet_tx_state.packet.flags.ACK) {
                pop_packet(dev);
                continue;
            }

            packet_tx_state.transmission_state = waiting_for_ack;
        }
    }
}

static void cc1101_isr_task(cc1101_handle_t &dev) {
    gpio_v2_line_event ev;
    
    while(true) {
        const ssize_t n = read(dev.GDO0_fd, &ev, sizeof(ev));
        if(n < 0) [[unlikely]] {
            continue;
        }

        dev.op_mut.lock();
        dev.operation_rdy = true;
        dev.op_mut.unlock();

        dev.op_cv.notify_all();
    }
}

static int cc1101_init_gpio(cc1101_handle_t &dev) {
    const int gpio_fd = open("/dev/gpiochip0", O_RDONLY);
    if(gpio_fd < 0) [[unlikely]] {
        return -1;
    }

    dev.gpio_fd = gpio_fd;
    return 0;
}

static int cc1101_init_irq(cc1101_handle_t &dev) {
    gpio_v2_line_request GDO0_req;
    memset(&GDO0_req, 0, sizeof(GDO0_req));
    strncpy(GDO0_req.consumer, "CC1101_DRIVER_GDO0", sizeof(GDO0_req.consumer) - 1);

    GDO0_req.num_lines = 1;
    GDO0_req.offsets[0] = GDO0;
    GDO0_req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED | GPIO_V2_LINE_FLAG_EDGE_FALLING;

    if (ioctl(dev.gpio_fd, GPIO_V2_GET_LINE_IOCTL, &GDO0_req) == -1) {
        close(dev.gpio_fd);

        return -1;
    }

    gpio_v2_line_request GDO2_req;
    memset(&GDO2_req, 0, sizeof(GDO2_req));
    strncpy(GDO2_req.consumer, "CC1101_DRIVER_GDO2", sizeof(GDO2_req.consumer) - 1);

    GDO2_req.num_lines = 1;
    GDO2_req.offsets[0] = GDO2;
    GDO2_req.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_DISABLED;

    if (ioctl(dev.gpio_fd, GPIO_V2_GET_LINE_IOCTL, &GDO2_req) == -1) {
        close(GDO0_req.fd);
        close(dev.gpio_fd);
        
        return -1;
    }

    dev.GDO0_fd = GDO0_req.fd;
    dev.GDO2_fd = GDO2_req.fd;

    return 0;
}

int cc1101_init(cc1101_handle_t &dev) {
    if(cc1101_init_gpio(dev) < 0) {
        std::cout << "GPIO init failed" << std::endl;
        return -1;
    }
    
    if(cc1101_init_spi(dev) < 0) {
        std::cout << "SPI init failed" << std::endl;
        return -1;
    }
    
    if(cc1101_check_presense(dev) < 0) {
        std::cout << "CC1101 not found!" << std::endl;
        return -1;
    }

    if(cc1101_reset(dev) < 0) {
        std::cout << "CC1101 reset failed" << std::endl;
        return -1;
    }

    if(cc1101_config(dev) < 0) {
        std::cout << "CC1101 configuration failed" << std::endl;
        return -1;
    }

    if(cc1101_init_irq(dev) < 0) {
        std::cout << "CC1101 IRQ init failed" << std::endl;
        return -1;
    }

    dev.handle_task = std::move(std::thread(cc1101_rx_tx_task, std::ref(dev)));
    dev.isr_task    = std::move(std::thread(cc1101_isr_task, std::ref(dev)));
    dev.current_seq = 0;
    dev.operation_rdy = false;

    std::cout << "Init completed!" << std::endl;
    return 0;
}

void cc1101_deinit(cc1101_handle_t &dev) {
    stop = true;
    dev.op_cv.notify_all();

    dev.handle_task.join();

    cc1101_set_idle(dev);

    close(dev.spi_fd);
    close(dev.GDO0_fd);
    close(dev.GDO2_fd);
    close(dev.gpio_fd);

    dev.isr_task.join();
}

void c1101_enqueue_packet(cc1101_handle_t &dev, cc1101_packet_t &packet) {
    packet.sequence_number = dev.current_seq;
    packet.packet_len     += PACKET_HEADER_SIZE;
    dev.current_seq++;

    dev.packet_tx_mut.lock();
    dev.packet_tx.emplace_back(packet);

    //Notify waiting TX thread
    dev.packet_tx_mut.unlock();
    dev.op_cv.notify_all();
}

void cc1101_enqueue_data(cc1101_handle_t &dev, const uint8_t dest_addr, const uint8_t *buff, const size_t len) {
    //Perform fragmentation
    const uint32_t fragments = len / PACKET_MAX_DATA_SIZE;
    for(size_t i = 0; i < fragments; i++) {
        const uint8_t data_size = std::min((size_t) PACKET_MAX_DATA_SIZE, len - i * PACKET_MAX_DATA_SIZE);
        cc1101_packet_t fragment {
            .packet_len = data_size,
            .dest_address = dest_addr,
            .source_address = dev.radio_address,
            .raw_flags = 0b10010000
        };
        
        std::memcpy(fragment.data, buff + i * PACKET_MAX_DATA_SIZE, data_size);
        c1101_enqueue_packet(dev, fragment);
    }
}

template<typename _Rep, typename _Perirod>
bool c1101_wait_for_packet(cc1101_handle_t &dev, cc1101_packet_t &packet, const std::chrono::duration<_Rep, _Perirod> &timeout) {
    std::unique_lock lk(dev.packet_rx_mut);
    if(!dev.packet_rx_cv.wait_for(lk, timeout, [&] { return !dev.packet_rx.empty(); }))
        return false;

    packet = std::move(dev.packet_rx.front());
    dev.packet_rx.pop();

    return true;
}

void c1101_wait_for_packet(cc1101_handle_t &dev, cc1101_packet_t &packet) {
    std::unique_lock lk(dev.packet_rx_mut);
    dev.packet_rx_cv.wait(lk, [&] { return !dev.packet_rx.empty(); });

    packet = std::move(dev.packet_rx.front());
    dev.packet_rx.pop();
}

void cc1101_synchronize(cc1101_handle_t &dev, const uint8_t dest_addr) {
    cc1101_packet_t syn_packet = {
        .packet_len = 0,
        .dest_address = dest_addr,
        .source_address = dev.radio_address,
        .raw_flags = PACKET_SYN
    };

    c1101_enqueue_packet(dev, syn_packet);

    cc1101_packet_t syn_ack_packet;
    c1101_wait_for_packet(dev, syn_ack_packet);

}

cc1101_handle_t dev;

void on_termination(int signal) {
    std::cout << "Terminating..." << std::endl;
    cc1101_deinit(dev); 
}

void register_signal_handler() {
    std::signal(SIGINT, on_termination);
    std::signal(SIGABRT, on_termination);
    std::signal(SIGINT, on_termination);
    std::signal(SIGKILL, on_termination);
}

int main() {
    register_signal_handler();

    if(cc1101_init(dev) < 0) {
        std::cout << "CC1101 init failed!" << std::endl;
        return -1;
    }

    if(cc1101_set_addr(dev, 0x01) < 0) {
        return -1;
    }

    if(cc1101_set_channel(dev, 0x0A) < 0) {
        return -1;
    }

    if(cc1101_set_rx(dev) < 0) {
        return -1;
    }

    //Initial ping
    cc1101_packet_t ping;
    ping.dest_address = 0x02;
    ping.source_address = 0x01;
    ping.flags.ACK  = 0;
    ping.flags.DATA = 1;
    ping.flags.FRAGMENT = 0;
    ping.flags.SYN = 0;
    ping.flags.reserved = 0;
    
    uint16_t i = 0, recv_i = 0;
    cc1101_packet_t received_packet;
    while (true) {
        sprintf((char*)ping.data, "Ping a tahle naprosto enormní zpráva %d", i++);
        ping.packet_len = strlen((char*)ping.data);

        
        std::this_thread::sleep_for(std::chrono::milliseconds(500 + rand() % 128));
        //auto time_begin = std::chrono::high_resolution_clock::now();
        c1101_enqueue_packet(dev, ping);

        //Roundtrip time...
        c1101_wait_for_packet(dev, received_packet);
        //auto time_end = std::chrono::high_resolution_clock::now();
        
        std::cout << (const char*) received_packet.data << std::endl;
        //std::cout << "Transmit time " << std::chrono::duration<double, std::milli>(time_end - time_begin) << std::endl;
    }
    
    cc1101_deinit(dev);
    return 0;
}