// ADC
#define ADC1_CHANNEL_SIZE 2   // PB1 (Battery Volt), PC2 (Battery Current)
#define ADC3_CHANNEL_SIZE 1   // PF9 (ADC_3 Extra)
#define ADC_CHANNELS (ADC1_CHANNEL_SIZE + ADC3_CHANNEL_SIZE)
#define ADC_VREF 3.3f         // STM32F767ZI ADC reference voltage

// DAC
#define DAC1_BUFFER_SIZE 1
#define DAC2_BUFFER_SIZE 1

// Digital I/O
#define NUM_DIGITAL_OUTPUTS 4 // LD1, LD2, LD3, PD5 (Digital_Extra1)
#define NUM_DIGITAL_INPUTS 4  // HALL1 (PA3), HALL2 (PF4), USER_Btn (PC13), PD6 (Digital_Extra1)

// Encoders & PWM (Carrier Board)
#define NUM_ENCODERS 4        // TIM2, TIM3, TIM4, TIM8
#define NUM_PWM_OUTPUTS 4     // TIM1 CH1..CH4 (SPARKmini 500-2500 us @ 100 Hz)
#define PWM_NEUTRAL_US 1500.0f
#define PWM_SPAN_US 1000.0f

// Controller Constants
#define MAX_MONITORS 4
#define MAX_SWERVE_MODULES 4
#define NUM_SWERVE_MODULES 2
