#include "main.h"
#include "config.h"
#include "eth/artnet.h"
#include "eth/dhcp_server.h"
#include "eth/http_custom.h"
#include "eth/ncm_netif.h"
#include "lwip/apps/httpd.h"
#include "lwip/apps/mdns.h"
#include "lwip/igmp.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "ncm_device.h"
#include "profiling.h"
#include "systimer.h"
#include "usart.h"
#include "usb.h"

static void Clock_Init(void);
static void GPIO_Init(void);
static void ReadPortConfig(void);

static unsigned char portConfig[] = {0, 0, 0, 0};
static struct netif ncm_if;

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {
    // Jump to bootloader triggered
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    if (TAMP->BKP0R == 0xF0) {
        PWR->CR1 |= PWR_CR1_DBP;
        TAMP->BKP0R = 0x00;
        PWR->CR1 &= ~PWR_CR1_DBP;
        SYSCFG->MEMRMP |= 0x01;
        void (*SysMemBootJump)(void) = (void (*)(void))(*((unsigned long *)(STM32_SYSMEM + 4)));
        __set_MSP(*(unsigned long *)STM32_SYSMEM);
        SysMemBootJump();
    }

    Clock_Init();
    Systick_Init();
    GPIO_Init();

    USB_Init();

    lwip_init();
    httpd_init();
    igmp_init();
    mdns_resp_init();

    netif_add(&ncm_if, IP4_ADDR_ANY, IP4_ADDR_ANY, IP4_ADDR_ANY, NULL, ncm_netif_init, netif_input);
    netif_set_default(&ncm_if);
    netif_set_up(&ncm_if);

    ReadPortConfig();

    DhcpServer_Init();
    Config_Init(&ncm_if, portConfig);
    USART_Init(Config_GetActive());
    ArtNet_Init(&ncm_if);
    httpc_init(&ncm_if);

    igmp_start(&ncm_if);
    mdns_resp_add_netif(&ncm_if, "artnet", 3600);

    unsigned int last_inputTick = 0;
    unsigned int last_forcedInputTick = 0;
    unsigned int resetTimer = 0;

    while (1) {
        ncm_netif_poll(&ncm_if);

        if (sys_now() - last_inputTick > 24) {
            if (sys_now() - last_forcedInputTick > 1000) {
                ArtNet_InputTick(1);
                last_forcedInputTick = sys_now();
            } else {
                ArtNet_InputTick(0);
            }

            NCM_FlushTx();
            last_inputTick = sys_now();
        }

        sys_check_timeouts();
        ArtNet_TimeoutTick();
        httpc_timeout();

        // Reset button
        if (GPIOA->IDR & (1 << 5)) {
            if (resetTimer != 0) {
                if (sys_now() - resetTimer > 5000) {
                    Config_Reset();
                    resetTimer = 0;
                }
            } else {
                resetTimer = sys_now();
            }
        } else {
            resetTimer = 0;
        }

        USART_Tick();
    }
}

/**
 * @brief Get the configuration for each port based on the dip switches
 * @details
 * GND = Output
 * 3.3V = Input
 */
static void ReadPortConfig() {
    // Enable inputs on PortA0..3 with pull down
    GPIOA->MODER &= ~(GPIO_MODER_MODE0_Msk | GPIO_MODER_MODE1_Msk | GPIO_MODER_MODE2_Msk | GPIO_MODER_MODE3_Msk);
    GPIOA->PUPDR |= GPIO_PUPDR_PUPD0_1 | GPIO_PUPDR_PUPD1_1 | GPIO_PUPDR_PUPD2_1 | GPIO_PUPDR_PUPD3_1;

    // detect configuration, port mapping is reverse to ports
    for (int i = 0; i < 4; i++) {
        if ((GPIOA->IDR & (1 << (3 - i))) != 0) {
            portConfig[i] = ARTNET_INPUT;
        } else {
            portConfig[i] = ARTNET_OUTPUT;
        }
    }

    // Disable Ports
    GPIOA->MODER |= (GPIO_MODER_MODE0_Msk | GPIO_MODER_MODE1_Msk | GPIO_MODER_MODE2_Msk | GPIO_MODER_MODE3_Msk);
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
static void Clock_Init(void) {
    RCC->CR |= RCC_CR_HSEON | RCC_CR_HSION;

    // Configure PLL (R=143.75, Q=47.92)
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {
    }
    RCC->PLLCFGR |= RCC_PLLCFGR_PLLSRC_HSE | RCC_PLLCFGR_PLLM_0 | (23 << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLQ_1;
    RCC->PLLCFGR |= RCC_PLLCFGR_PLLREN | RCC_PLLCFGR_PLLQEN;
    RCC->CR |= RCC_CR_PLLON;

    // Select PLL as main clock, AHB/2, Wait and then transition into boost mode
    RCC->CFGR |= RCC_CFGR_HPRE_3 | RCC_CFGR_SW_PLL;
    PWR->CR5 &= ~PWR_CR5_R1MODE;
    unsigned int latency = FLASH->ACR;
    latency &= ~0xFF;
    latency |= 4;
    FLASH->ACR = latency;
    while ((FLASH->ACR & FLASH_ACR_LATENCY_Msk) != 4) {
    }
    RCC->CFGR &= ~RCC_CFGR_HPRE_3;

    // Select & Enable IO Clocks (PLL > USB; PLLC (71.875) > UART & I²C)
    RCC->CCIPR = RCC_CCIPR_CLK48SEL_1;
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USBEN | RCC_APB1ENR1_USART2EN;

    // Enable DMAMUX & DMA1 Clock
    RCC->AHB1ENR |= RCC_AHB1ENR_DMAMUX1EN | RCC_AHB1ENR_DMA1EN;

    // Configure RTC-Clock for Backup registers, if necessary
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    if ((RCC->BDCR & RCC_BDCR_RTCEN) == 0) {
        PWR->CR1 |= PWR_CR1_DBP;
        RCC->BDCR |= 0x02 << RCC_BDCR_RTCSEL_Pos;
        RCC->BDCR |= RCC_BDCR_RTCEN;
        PWR->CR1 &= ~PWR_CR1_DBP;
    }

    while ((RCC->CFGR & RCC_CFGR_SWS_Msk) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClockUpdate();
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void GPIO_Init(void) {
    /*  PA
        1 > DMX Direction Output
        11 & 12 > USB
        13 & 14 > SWDIO & SWCLK
     */
    GPIOA->MODER &= ~(GPIO_MODER_MODE1);
    GPIOA->MODER |= GPIO_MODER_MODE1_0;
    GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD1);

    /* PB
        3 & 4 > DMX TX,RX
        8 > BOOT0
     */
    GPIOB->AFR[0] = (7 << GPIO_AFRL_AFSEL3_Pos) | (7 << GPIO_AFRL_AFSEL4_Pos);
    GPIOB->MODER &= ~(GPIO_MODER_MODE3 | GPIO_MODER_MODE4 | GPIO_MODER_MODE8);
    GPIOB->MODER |= GPIO_MODER_MODE3_1 | GPIO_MODER_MODE4_1;
    GPIOB->PUPDR |= GPIO_PUPDR_PUPD4_0;
}

void NMI_Handler() {
}

void HardFault_Handler() {
    while (1) {
    }
}
