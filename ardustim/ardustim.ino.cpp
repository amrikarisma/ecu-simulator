# 1 "/var/folders/9r/z828plzd0b99yr9rkpch4lsh0000gn/T/tmps_hx0o3v"
#include <Arduino.h>
# 1 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
# 22 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
#include "defines.h"
#include "ardustim.h"
#include "enums.h"
#include "comms.h"
#include "storage.h"
#include "user_defaults.h"
#include "wheel_defs.h"
#include <avr/pgmspace.h>
#include <EEPROM.h>
#include <LiquidCrystal.h>



volatile uint8_t fraction = 0;

volatile uint16_t adc0;
volatile uint16_t adc1;

volatile uint32_t oc_remainder = 0;


volatile uint8_t analog_port = 0;
volatile bool adc0_read_complete = false;
volatile bool adc1_read_complete = false;
volatile bool reset_prescaler = false;
volatile bool normal = true;
volatile bool sweep_reset_prescaler = true;
volatile bool sweep_lock = false;
volatile uint8_t output_invert_mask = 0x00;
volatile uint8_t sweep_direction = ASCENDING;
volatile byte total_sweep_stages = 0;
volatile uint8_t sweep_stage = 0;
volatile uint8_t prescaler_bits = 0;
volatile uint8_t last_prescaler_bits = 0;
volatile uint8_t mode = 0;
volatile uint16_t new_OCR1A = 5000;
volatile uint16_t edge_counter = 0;


uint8_t bitshift = 0;
uint16_t sweep_low_rpm = 250;
uint16_t sweep_high_rpm = 4000;
uint16_t sweep_rate = 1;

sweep_step *SweepSteps;


const int rs = 8, en = 9, d4 = 4, d5 = 5, d6 = 6, d7 = 7;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

unsigned long previousMillis = 0;
const long interval = 200;
volatile bool debouce = true;
volatile bool serial_upd = false;

#define pri_out 12
#define pri_outN 13

#define sec_out 2
#define sec_outN 3

#define sync_out 11






wheels Wheels[MAX_WHEELS] = {
#if defined _HONDA_30DEG
  { honda_30deg_friendly_name, Honda_30deg, 0.1, 12, 360 },
#endif
#if defined _HONDA_30DEG90
  { honda_30deg_90_friendly_name, Honda_30deg90, 0.1, 12, 360 },
#endif
#if defined _HONDA_30DEG60
  { honda_30deg_60_friendly_name, Honda_30deg60, 0.1, 12, 360 },
#endif
#if defined _YAMAHA_60DEG
  { yamaha_60deg_friendly_name, Yamaha_60deg, 0.1, 12, 360 },
#endif
#if defined _SINGLE40
  { single40_friendly_name, Single40, 0.075, 9, 360 },
#endif

#if defined _KAWAZX6
  { kawasaki_zx6_friendly_name, KawasakiZX6, 0.6, 72, 360 },
#endif
#if defined _KAWAZXR250
  { kawasaki_zxr250_friendly_name, KawasakiZXR250, 0.5, 60, 360 },
#endif
#if defined _SUZIBANDIT
  { suzuki_bandit_friendly_name, SuzukiBandit, 0.6, 72, 360 },
#endif


#if defined _BMW_BOXER
  { bmwp_friendly_name, bmwp, 0.0667, 8, 360 },
#endif

#if defined _BMW_BOXER_
  { bmwn_friendly_name, bmwn, 0.0667, 8, 360 },
#endif

#if defined _HONDA_CG150_
  { honda_cg150_friendly_name, hondacg150, 0.6, 72, 360 },
#endif

#if defined _DUCATI_
  { Ducati_friendly_name, ducati48_3, 0.8, 96, 360 },
#endif

#if defined _VIRAGO250_
  { Virago250_friendly_name, virago250, 0.3, 36, 360 },
#endif

#if defined _VIRAGO750_
  { Virago750_friendly_name, virago750, 0.6, 72, 360 },
#endif




#if defined _DIZZY_FOUR_CYLINDER
  { dizzy_four_cylinder_friendly_name, dizzy_four_cylinder, 0.03333, 4, 360 },
#endif
#if defined _DIZZY_SIX_CYLINDER
  { dizzy_six_cylinder_friendly_name, dizzy_six_cylinder, 0.05, 6, 360 },
#endif
#if defined _DIZZY_EIGHT_CYLINDER
  { dizzy_eight_cylinder_friendly_name, dizzy_eight_cylinder, 0.06667, 8, 360 },
#endif
#if defined _SIXTY_MINUS_TWO
  { sixty_minus_two_friendly_name, sixty_minus_two, 1.0, 120, 360 },
#endif
#if defined _SIXTY_MINUS_TWO_WITH_CAM
  { sixty_minus_two_with_cam_friendly_name, sixty_minus_two_with_cam, 1.0, 240, 720 },
#endif
#if defined _SIXTY_MINUS_TWO_WITH_HALFMOON_CAM
  { sixty_minus_two_with_halfmoon_cam_friendly_name, sixty_minus_two_with_halfmoon_cam, 1.0, 240, 720 },
#endif
#if defined _THIRTY_SIX_MINUS_ONE
  { thirty_six_minus_one_friendly_name, thirty_six_minus_one, 0.6, 72, 360 },
#endif
#if defined _TWENTY_FOUR_MINUS_ONE
  { twenty_four_minus_one_friendly_name, twenty_four_minus_one, 0.5, 48, 360 },
#endif
#if defined _FOUR_MINUS_ONE_WITH_CAM
  { four_minus_one_with_cam_friendly_name, four_minus_one_with_cam, 0.06667, 16, 720 },
#endif
#if defined _EIGHT_MINUS_ONE
  { eight_minus_one_friendly_name, eight_minus_one, 0.13333, 16, 360 },
#endif
#if defined _SIX_MINUS_ONE_WITH_CAM
  { six_minus_one_with_cam_friendly_name, six_minus_one_with_cam, 0.15, 36, 720 },
#endif
#if defined _TWELVE_MINUS_ONE_WITH_CAM
  { twelve_minus_one_with_cam_friendly_name, twelve_minus_one_with_cam, 0.6, 144, 720 },
#endif
#if defined _FOURTY_MINUS_ONE
  { fourty_minus_one_friendly_name, fourty_minus_one, 0.66667, 80, 360 },
#endif
#if defined _DIZZY_FOUR_TRIGGER_RETURN
  { dizzy_four_trigger_return_friendly_name, dizzy_four_trigger_return, 0.15, 9, 720 },
#endif
#if defined _ODDFIRE_VR
  { oddfire_vr_friendly_name, oddfire_vr, 0.2, 24, 360 },
#endif
#if defined _OPTISPARK_LT1
  { optispark_lt1_friendly_name, optispark_lt1, 3.0, 720, 720 },
#endif
#if defined _TWELVE_MINUS_THREE
  { twelve_minus_three_friendly_name, twelve_minus_three, 0.4, 48, 360 },
#endif
#if defined _THIRTY_SIX_MINUS_TWO_TWO_TWO
  { thirty_six_minus_two_two_two_friendly_name, thirty_six_minus_two_two_two, 0.6, 72, 360 },
#endif
#if defined _THIRTY_SIX_MINUS_TWO_TWO_TWO_H6
  { thirty_six_minus_two_two_two_h6_friendly_name, thirty_six_minus_two_two_two_h6, 0.6, 72, 360 },
#endif
#if defined _THIRTY_SIX_MINUS_TWO_TWO_TWO_WITH_CAM
  { thirty_six_minus_two_two_two_with_cam_friendly_name, thirty_six_minus_two_two_two_with_cam, 0.6, 144, 720 },
#endif
#if defined _FOURTY_TWO_HUNDRED_WHEEL
  { fourty_two_hundred_wheel_friendly_name, fourty_two_hundred_wheel, 0.6, 72, 360 },
#endif
#if defined _THIRTY_SIX_MINUS_ONE_WITH_CAM_FE3
  { thirty_six_minus_one_with_cam_fe3_friendly_name, thirty_six_minus_one_with_cam_fe3, 0.6, 144, 720 },
#endif
#if defined _SIX_G_SEVENTY_TWO_WITH_CAM
  { six_g_seventy_two_with_cam_friendly_name, six_g_seventy_two_with_cam, 0.6, 144, 720 },
#endif
#if defined _BUELL_ODDFIRE_CAM
  { buell_oddfire_cam_friendly_name, buell_oddfire_cam, 0.33333, 80, 720 },
#endif
#if defined _GM_LS1_CRANK_AND_CAM
  { gm_ls1_crank_and_cam_friendly_name, gm_ls1_crank_and_cam, 6.0, 720, 720 },
#endif
#if defined _LOTUS_THIRTY_SIX_MINUS_ONE_ONE_ONE_ONE
  { lotus_thirty_six_minus_one_one_one_one_friendly_name, lotus_thirty_six_minus_one_one_one_one, 0.6, 72, 360 },
#endif
#if defined _HONDA_RC51_WITH_CAM
  { honda_rc51_with_cam_friendly_name, honda_rc51_with_cam, 0.2, 48, 720 },
#endif
#if defined _THIRTY_SIX_MINUS_ONE_WITH_SECOND_TRIGGER
  { thirty_six_minus_one_with_second_trigger_friendly_name, thirty_six_minus_one_with_second_trigger, 0.6, 144, 720 },
#endif
#if defined _CHRYSLER_NGC_THIRTY_SIX_PLUS_TWO_MINUS_TWO_WITH_NGC4_CAM
  { chrysler_ngc_thirty_six_plus_two_minus_two_with_ngc4_cam_friendly_name, chrysler_ngc_thirty_six_plus_two_minus_two_with_ngc4_cam, 3.0, 720, 720 },
#endif
#if defined _CHRYSLER_NGC_THIRTY_SIX_MINUS_TWO_PLUS_TWO_WITH_NGC6_CAM
  { chrysler_ngc_thirty_six_minus_two_plus_two_with_ngc6_cam_friendly_name, chrysler_ngc_thirty_six_minus_two_plus_two_with_ngc6_cam, 3.0, 720, 720 },
#endif
#if defined _CHRYSLER_NGC_THIRTY_SIX_MINUS_TWO_PLUS_TWO_WITH_NGC8_CAM
  { chrysler_ngc_thirty_six_minus_two_plus_two_with_ngc8_cam_friendly_name, chrysler_ngc_thirty_six_minus_two_plus_two_with_ngc8_cam, 3.0, 720, 720 },
#endif
#if defined _WEBER_IAW_WITH_CAM
  { weber_iaw_with_cam_friendly_name, weber_iaw_with_cam, 1.2, 144, 720 },
#endif
#if defined _FIAT_ONE_POINT_EIGHT_SIXTEEN_VALVE_WITH_CAM
  { fiat_one_point_eight_sixteen_valve_with_cam_friendly_name, fiat_one_point_eight_sixteen_valve_with_cam, 3.0, 720, 720 },
#endif
#if defined _THREE_SIXTY_NISSAN_CAS
  { three_sixty_nissan_cas_friendly_name, three_sixty_nissan_cas, 3.0, 720, 720 },
#endif
#if defined _TWENTY_FOUR_MINUS_TWO_WITH_SECOND_TRIGGER
  { twenty_four_minus_two_with_second_trigger_friendly_name, twenty_four_minus_two_with_second_trigger, 0.3, 72, 720 },
#endif
#if defined _YAMAHA_EIGHT_TOOTH_WITH_CAM
  { yamaha_eight_tooth_with_cam_friendly_name, yamaha_eight_tooth_with_cam, 0.26667, 64, 720 },
#endif
#if defined _GM_FOUR_TOOTH_WITH_CAM
  { gm_four_tooth_with_cam_friendly_name, gm_four_tooth_with_cam, 0.06666, 8, 720 },
#endif
#if defined _GM_SIX_TOOTH_WITH_CAM
  { gm_six_tooth_with_cam_friendly_name, gm_six_tooth_with_cam, 0.1, 12, 720 },
#endif
#if defined _GM_EIGHT_TOOTH_WITH_CAM
  { gm_eight_tooth_with_cam_friendly_name, gm_eight_tooth_with_cam, 0.13333, 16, 720 },
#endif
#if defined _VOLVO_D12ACD_WITH_CAM
  { volvo_d12acd_with_cam_friendly_name, volvo_d12acd_with_cam, 4.0, 480, 720 },
#endif
#if defined _MAZDA_THIRTY_SIX_MINUS_TWO_TWO_TWO_WITH_SIX_TOOTH_CAM
  { mazda_thirty_six_minus_two_two_two_with_six_tooth_cam_friendly_name, mazda_thirty_six_minus_two_two_two_with_six_tooth_cam, 1.5, 360, 720 },
#endif
#if defined _MITSUBISH_4g63_4_2
  { mitsubishi_4g63_4_2_friendly_name, mitsubishi_4g63_4_2, 0.6, 144, 720 },
#endif
#if defined _AUDI_135_WITH_CAM
  { audi_135_with_cam_friendly_name, audi_135_with_cam, 1.5, 1080, 720 },
#endif
#if defined _HONDA_D17_NO_CAM
  { honda_d17_no_cam_friendly_name, honda_d17_no_cam, 0.6, 144, 720 },
#endif
#if defined _MAZDA_323_AU
  { mazda_323_au_friendly_name, mazda_323_au, 1, 30, 720 },
#endif
#if defined _DAIHATSU_3CYL
  { daihatsu_3cyl_friendly_name, daihatsu_3cyl, 0.8, 144, 360 },
#endif
#if defined _MIATA_9905
  { miata_9905_friendly_name, miata_9905, 0.6, 144, 720 },
#endif
#if defined _TWELVE_WITH_CAM
  { twelve_with_cam_friendly_name, twelve_with_cam, 0.6, 144, 720 },
#endif
#if defined _TWENTY_FOUR_WITH_CAM
  { twenty_four_with_cam_friendly_name, twelve_with_cam, 0.6, 144, 720 },
#endif
#if defined _SUBARU_SIX_SEVEN
  { subaru_six_seven_name_friendly_name, subaru_six_seven, 3.0, 720, 720 },
#endif
#if defined _GM_7X
  { gm_seven_x_friendly_name, gm_seven_x, 1.502, 180, 720 },
#endif
#if defined _FOUR_TWENTY_A
  { four_twenty_a_friendly_name, four_twenty_a, 0.6, 144, 720 },
#endif
#if defined _FORD_ST170
  { ford_st170_friendly_name, ford_st170, 3.0, 720, 720 },
#endif
#if defined _MITSUBISHI_3A92
  { mitsubishi_3A92_friendly_name, mitsubishi_3A92, 0.6, 144, 720 },
#endif
#if defined _TOYOTA_4AGE_CAS
  { Toyota_4AGE_CAS_friendly_name, toyota_4AGE_CAS, 0.333, 144, 720 },
#endif
#if defined _TOYOTA_4AGZE
  { Toyota_4AGZE_friendly_name, toyota_4AGZE, 0.333, 144, 720 },
#endif
#if defined _SUZUKI_DRZ400
  { Suzuki_DRZ400_friendly_name, suzuki_DRZ400,0.6, 72, 360},
#endif
};
void setup();
void loop();
void serialEvent();
void reset_new_OCR1A(uint32_t new_rpm);
uint8_t get_bitshift_from_prescaler(uint8_t *prescaler_bits);
uint16_t get_rpm_from_tcnt(uint16_t *tcnt, uint8_t *prescaler_bits);
void get_prescaler_bits(uint32_t *potential_oc_value, uint8_t *prescaler, uint8_t *bitshift);
void LCD_Update(bool line);
void Proc_keys(char but);
char Button_Press(uint16_t x);
void loadConfig();
void saveConfig();
#line 318 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
void setup() {
  serialSetup();
  loadConfig();
  lcd.begin(16, 2);
  lcd.print("  dr7gallery  ");

  lcd.setCursor(0,1);
  lcd.print("  05/03/2025 ");

  delay(2000);

  LCD_Update(0);
  LCD_Update(1);

  cli();



  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;


  OCR1A = 1000;


  TCCR1B |= (1 << WGM12);

  TCCR1B |= (1 << CS10);

  TIMSK1 |= (1 << OCIE1A);


  TCCR2A = 0;
  TCCR2B = 0;
  TCNT2 = 0;


  OCR2A = 249;


  TCCR2A |= (1 << WGM21);

  TCCR2B |= (1 << CS22);

  TIMSK2 |= (1 << OCIE2A);
# 379 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
  ADMUX = B01000000;
# 390 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
  ADCSRA |= B10000000;


  ADCSRA |= B00100000;




  ADCSRB &= B11111000;



  ADCSRA |= B00000111;



  ADCSRA |= B00001000;


  pinMode(8, OUTPUT);
  pinMode(9, OUTPUT);




  pinMode(10, INPUT);

  pinMode(pri_out, OUTPUT);
  pinMode(pri_outN, OUTPUT);
  pinMode(sec_out, OUTPUT);
  pinMode(sec_outN, OUTPUT);

  pinMode(sync_out, OUTPUT);

#if defined(__AVR_ATmega1280__) || defined(__AVR_ATmega2560__)
  pinMode(53, OUTPUT);
  pinMode(52, OUTPUT);
#endif

  sei();

  ADCSRA |= B01000000;

  reset_new_OCR1A(wanted_rpm);

}







ISR(ADC_vect){
uint16_t adc_conv;

  adc_conv = ADCL | (ADCH << 8);

  switch(analog_port)
  {
   case 0:
  adc0 = adc_conv;
  ADMUX = B01000000;
  analog_port = 1;
  adc0_read_complete = true;
     break;
  case 1:
  adc1 = adc_conv;
  ADMUX = B01000001;
  analog_port = 0;
  adc1_read_complete = true;
     break;
  }
 ADCSRA |= B01000000;

}







ISR(TIMER2_COMPA_vect) {

  if ( mode != LINEAR_SWEPT_RPM)
  {

    return;
  }
  if (sweep_lock)
  {

    return;
  }
  sweep_lock = true;
  if (sweep_reset_prescaler)
  {
    sweep_reset_prescaler = false;
    reset_prescaler = true;
    prescaler_bits = SweepSteps[sweep_stage].prescaler_bits;
    last_prescaler_bits = prescaler_bits;
  }

  if (sweep_direction == ASCENDING)
  {
    oc_remainder += SweepSteps[sweep_stage].remainder_per_isr;



    while (oc_remainder > FACTOR_THRESHOLD)
    {
      fraction++;
      oc_remainder -= FACTOR_THRESHOLD;
    }
    if (new_OCR1A > SweepSteps[sweep_stage].ending_ocr)
    {
      new_OCR1A -= (SweepSteps[sweep_stage].tcnt_per_isr + fraction);
      fraction = 0;
    }
    else
    {
      sweep_stage++;
      oc_remainder = 0;
      if (sweep_stage < total_sweep_stages)
      {



        new_OCR1A = SweepSteps[sweep_stage].beginning_ocr;
        if (SweepSteps[sweep_stage].prescaler_bits != last_prescaler_bits)
          sweep_reset_prescaler = true;
      }
      else
      {
        sweep_stage--;
        sweep_direction = DESCENDING;
        new_OCR1A = SweepSteps[sweep_stage].ending_ocr;
        if (SweepSteps[sweep_stage].prescaler_bits != last_prescaler_bits)
          sweep_reset_prescaler = true;
        PORTD |= 1 << 7;
      }

    }
  }
  else
  {
    oc_remainder += SweepSteps[sweep_stage].remainder_per_isr;
    while (oc_remainder > FACTOR_THRESHOLD)
    {
      fraction++;
      oc_remainder -= FACTOR_THRESHOLD;
    }
    if (new_OCR1A < SweepSteps[sweep_stage].beginning_ocr)
    {
      new_OCR1A += (SweepSteps[sweep_stage].tcnt_per_isr + fraction);
      fraction = 0;
    }
    else
    {
      sweep_stage--;
      oc_remainder = 0;
      if (sweep_stage >= 0)
      {
        new_OCR1A = SweepSteps[sweep_stage].ending_ocr;
        if (SweepSteps[sweep_stage].prescaler_bits != last_prescaler_bits)
          sweep_reset_prescaler = true;
      }
      else
      {
        sweep_stage++;
        sweep_direction = ASCENDING;
        new_OCR1A = SweepSteps[sweep_stage].beginning_ocr;
        if (SweepSteps[sweep_stage].prescaler_bits != last_prescaler_bits)
          sweep_reset_prescaler = true;
        PORTD &= ~(1<<7);
      }
    }
  }
  sweep_lock = false;


}






ISR(TIMER1_COMPA_vect) {

  uint8_t aux;

   aux = output_invert_mask ^ pgm_read_byte(&Wheels[selected_wheel].edge_states_ptr[edge_counter]);

  switch(aux)
  {
  case 0:
    digitalWrite(pri_out, LOW);
    digitalWrite(pri_outN, HIGH);
    digitalWrite(sec_out, LOW);
    digitalWrite(sec_outN, HIGH);
    break;
  case 1:
    digitalWrite(pri_out, HIGH);
    digitalWrite(pri_outN, LOW);
    digitalWrite(sec_out, LOW);
    digitalWrite(sec_outN, HIGH);
    break;
  case 2:
    digitalWrite(pri_out, LOW);
    digitalWrite(pri_outN, HIGH);
    digitalWrite(sec_out, HIGH);
    digitalWrite(sec_outN, LOW);
    break;
  case 3:
    digitalWrite(pri_out, HIGH);
    digitalWrite(pri_outN, LOW);
    digitalWrite(sec_out, HIGH);
    digitalWrite(sec_outN, LOW);

    break;
  default: break;
  }


  if (normal)
  {
    edge_counter++;
    if (edge_counter == Wheels[selected_wheel].wheel_max_edges) {
      edge_counter = 0;
    }
  }
  else
  {
    if (edge_counter == 0)
      edge_counter = Wheels[selected_wheel].wheel_max_edges;
    edge_counter--;
  }



  if (reset_prescaler)
  {
    TCCR1B &= ~((1 << CS10) | (1 << CS11) | (1 << CS12));
    TCCR1B |= prescaler_bits;
    reset_prescaler = false;
  }


  if(edge_counter<2)
  digitalWrite(sync_out, HIGH);
  else
    digitalWrite(sync_out, LOW);


  OCR1A = new_OCR1A;
}

void loop()
{
  uint16_t tmp_rpm = 0;




 unsigned long currentMillis;
 char button;



  if(mode == POT_RPM)
  {
    if (adc1_read_complete == true)
    {
      adc1_read_complete = false;
      tmp_rpm = adc1 << TMP_RPM_SHIFT;
      if (tmp_rpm > TMP_RPM_CAP) { tmp_rpm = TMP_RPM_CAP; }
      wanted_rpm = tmp_rpm;
      reset_new_OCR1A(tmp_rpm);
    }
  }



  currentMillis = millis();

  if (currentMillis - previousMillis >= interval)
  { previousMillis = currentMillis;

  if (adc0_read_complete == true)
     {
   adc0_read_complete = false;

   if(button = Button_Press(adc0))
   {
   Proc_keys(button);
   }

  }
  if(mode == POT_RPM) LCD_Update(1);

  if(serial_upd)
  {
   LCD_Update(0);
   LCD_Update(1);
   serial_upd = false;
  }
  }

}

void serialEvent()
{

    commandParser();
 serial_upd = true;

}

void reset_new_OCR1A(uint32_t new_rpm)
{
  uint32_t tmp;
  uint8_t bitshift;
  uint8_t tmp_prescaler_bits;
  tmp = (uint32_t)(8000000.0/(Wheels[selected_wheel].rpm_scaler * (float)(new_rpm < 10 ? 10:new_rpm)));



  get_prescaler_bits(&tmp,&tmp_prescaler_bits,&bitshift);




  new_OCR1A = (uint16_t)(tmp >> bitshift);
  prescaler_bits = tmp_prescaler_bits;
  reset_prescaler = true;
}


uint8_t get_bitshift_from_prescaler(uint8_t *prescaler_bits)
{
  switch (*prescaler_bits)
  {
    case PRESCALE_1024:
    return 10;
    case PRESCALE_256:
    return 8;
    case PRESCALE_64:
    return 6;
    case PRESCALE_8:
    return 3;
    case PRESCALE_1:
    return 0;
  }
  return 0;
}
# 755 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
uint16_t get_rpm_from_tcnt(uint16_t *tcnt, uint8_t *prescaler_bits)
{
  bitshift = get_bitshift_from_prescaler(prescaler_bits);
  return (uint16_t)((float)(8000000 >> bitshift)/(Wheels[selected_wheel].rpm_scaler*(*tcnt)));
}



void get_prescaler_bits(uint32_t *potential_oc_value, uint8_t *prescaler, uint8_t *bitshift)
{
  if (*potential_oc_value >= 16777216)
  {
    *prescaler = PRESCALE_1024;
    *bitshift = 10;
  }
  else if (*potential_oc_value >= 4194304)
  {
    *prescaler = PRESCALE_256;
    *bitshift = 8;
  }
  else if (*potential_oc_value >= 524288)
  {
    *prescaler = PRESCALE_64;
    *bitshift = 6;
  }
  else if (*potential_oc_value >= 65536)
  {
    *prescaler = PRESCALE_8;
    *bitshift = 3;
  }
  else
  {
    *prescaler = PRESCALE_1;
    *bitshift = 0;
  }
}
# 807 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/ardustim.ino"
sweep_step *build_sweep_steps(uint32_t *low_rpm_tcnt, uint32_t *high_rpm_tcnt, uint8_t *total_stages)
{
  sweep_step *steps;
  uint8_t prescaler_bits;
  uint8_t bitshift;
  uint32_t tmp = *low_rpm_tcnt;






  steps = (sweep_step *)malloc(sizeof(sweep_step)*(*total_stages));

#ifdef MORE_LINEAR_SWEEP
  for (uint8_t i = 0; i < (*total_stages); i+=2)
#else
  for (uint8_t i = 0; i < (*total_stages); i++)
#endif
  {



    get_prescaler_bits(&tmp, &steps[i].prescaler_bits, &bitshift);

    steps[i].beginning_ocr = (uint16_t)(tmp >> bitshift);
    if ((tmp >> 1) < (*high_rpm_tcnt))
      steps[i].ending_ocr = (uint16_t)((*high_rpm_tcnt) >> bitshift);
    else
      steps[i].ending_ocr = (uint16_t)(tmp >> (bitshift + 1));
    tmp = tmp >> 1;





  }
  return steps;
}


void LCD_Update(bool line)
{
 char buf[16];

 if(!line)
 {
  strncpy_P(buf,Wheels[selected_wheel].decoder_name,16);
  lcd.setCursor(0,0);
  lcd.print("                ");
  lcd.setCursor(0,0);
  lcd.print(buf);
 }

 else
 {
  switch(mode)
  {
   case LINEAR_SWEPT_RPM:
    sprintf(buf,"SWP %5d  %5d",sweep_low_rpm,sweep_high_rpm);
    break;
   case FIXED_RPM:
    sprintf(buf,"FIX  %5d RPM  ",wanted_rpm);
    break;
   case POT_RPM:
    sprintf(buf,"POT  %5d RPM  ",wanted_rpm);
    break;
  }

  lcd.setCursor(0,1);
  lcd.print(buf);
 }
}


void Proc_keys(char but)
{




 if(debouce)
    {
   switch(but)
   {
           case 'L':
        if(mode == FIXED_RPM)
     {
      if(wanted_rpm>100)
      {
       wanted_rpm -= 100;
       setRPM(wanted_rpm);
       LCD_Update(1);
      }
     }
        break;

   case 'R':
        if(mode == FIXED_RPM)
     {
      if(wanted_rpm<16000)
      {
       wanted_rpm += 100;
       setRPM(wanted_rpm);
       LCD_Update(1);
      }
     }
        break;

     case 'D':
    edge_counter = 0;
    if (selected_wheel == 0)
    selected_wheel = MAX_WHEELS-1;
   else
    selected_wheel--;

   display_new_wheel();
   debouce = false;
   LCD_Update(0);
      break;

    case 'U':
    edge_counter = 0;
    if (selected_wheel == (MAX_WHEELS-1))
     selected_wheel = 0;
    else
     selected_wheel++;
    display_new_wheel();
       debouce = false;
    LCD_Update(0);
       break;

  case 'S':
     mode++;
     if(mode == MAX_MODES)
      mode = 0;
     if(mode == FIXED_RPM)
     {
      wanted_rpm = 2500;
      setRPM(wanted_rpm);
     }

     if(mode == LINEAR_SWEPT_RPM)
     {
     sweep_low_rpm = 100;
     sweep_high_rpm = 4000;
     compute_sweep_stages(&sweep_low_rpm, &sweep_high_rpm);
     }
     debouce = false;
     LCD_Update(1);
     break;

      }

 }

}

char Button_Press(uint16_t x)
{
 if(x>750) {debouce = true; return 0;}
 if(x>500) return 'S';
 if(x>300) return 'L';
 if(x>150) return 'D';
 if(x>50) return 'U';
 if(x<50) return 'R';
}
# 1 "/Users/amri/DIY_ECU/program/ecu-simulator/ardustim/storage.ino"
#include "storage.h"
#include "EEPROM.h"
#include "wheel_defs.h"
#include "user_defaults.h"
#include "ardustim.h"
#include "enums.h"

void loadConfig()
{
  if(EEPROM.read(EEPROM_VERSION) == 255)

  {

    selected_wheel = 0;
    wanted_rpm = 3000;
    mode = POT_RPM;
  }
  else
  {
    selected_wheel = EEPROM.read(EEPROM_CURRRENT_WHEEL);
    mode = EEPROM.read(EEPROM_CURRENT_RPM_MODE);

    byte highByte = EEPROM.read(EEPROM_CURRENT_RPM);
    byte lowByte = EEPROM.read(EEPROM_CURRENT_RPM+1);
    wanted_rpm = word(highByte, lowByte);



    if(selected_wheel >= MAX_WHEELS) { selected_wheel = 0; }
    if(mode >= MAX_MODES) { mode = FIXED_RPM; }
    if(wanted_rpm > 15000) { wanted_rpm = 4000; }
  }
}

void saveConfig()
{
  EEPROM.update(EEPROM_CURRRENT_WHEEL, selected_wheel);
  EEPROM.update(EEPROM_CURRENT_RPM_MODE, mode);
  EEPROM.update(EEPROM_VERSION, EEPROM_CURRENT_VERSION);

  byte highByte = highByte(wanted_rpm);
  byte lowByte = lowByte(wanted_rpm);
  EEPROM.update(EEPROM_CURRENT_RPM, highByte);
  EEPROM.update(EEPROM_CURRENT_RPM+1, lowByte);
}