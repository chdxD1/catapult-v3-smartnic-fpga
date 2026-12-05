// Count I2C command FIFO entries produced by single volatile MMIO stores of different widths.
// gcc -O2 -o mmio_write_test mmio_write_test.c && sudo ./mmio_write_test /sys/bus/pci/devices/0000:08:00.0/resource0
#include <stdio.h>
#include <stdint.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
int main(int argc, char **argv) {
    int fd = open(argv[1], O_RDWR | O_SYNC);
    volatile uint8_t *b = mmap(NULL, 512, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    volatile uint32_t *w = (volatile uint32_t *)b;
    #define LVL (w[(0x100 + 0x18) / 4])
    w[0x80 / 4] = 1;                 // hold SDA low: core waits, FIFO accumulates
    w[(0x100 + 0x08) / 4] = 1;       // enable core
    usleep(1000);
    uint32_t l0 = LVL;
    w[0x100 / 4] = 0x280;            printf("32-bit store         -> +%u\n", LVL - l0); l0 = LVL;
    *(volatile uint16_t *)(b + 0x100) = 0x33; printf("16-bit store @+0     -> +%u\n", LVL - l0); l0 = LVL;
    *(volatile uint16_t *)(b + 0x102) = 0x33; printf("16-bit store @+2     -> +%u\n", LVL - l0); l0 = LVL;
    b[0x100] = 0x44;                 printf("8-bit store @+0      -> +%u\n", LVL - l0); l0 = LVL;
    b[0x101] = 0x44;                 printf("8-bit store @+1      -> +%u\n", LVL - l0); l0 = LVL;
    b[0x103] = 0x44;                 printf("8-bit store @+3      -> +%u\n", LVL - l0); l0 = LVL;
    w[(0x100 + 0x08) / 4] = 0; w[0x80 / 4] = 0; w[(0x100 + 0x10) / 4] = 0x1c;
    return 0;
}
