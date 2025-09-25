/*
 *  @author Tedd OKANO
 *
 *  Released under the MIT license
 */

#include	"r01lib.h"
#include	"afe/NAFE13388_UIM.h"
#include	"utils.h"

#include		<variant>

SPI				spi( ARD_MOSI, ARD_MISO, ARD_SCK, ARD_CS );	//	MOSI, MISO, SCLK, CS
NAFE13388_UIM	afe( spi );

constexpr auto		n_lc			= 8;
volatile bool		conversion_done	= false;
std::vector<raw_t>	dv( n_lc );

enum class Hv_Aip : uint8_t {
	internal_GND	= 0,
	AI1P,
	AI2P,
	AI3P,
	AI4P,
	REFH,
	REFL,
	AICOM,
};

enum class Hv_Ain : uint8_t {
	internal_GND	= 0,
	AI1N,
	AI2N,
	AI3N,
	AI4N,
	REFH,
	REFL,
	AICOM,
};

enum class Ch_Gain : uint8_t {
	_0_2	= 0,
	_0_4,
	_0_8,
	_1_0,
	_2_0,
	_4_0,
	_8_0,
	_16_0,
	COEFF8,
	COEFF9,
	COEFF10,
	COEFF11,
	COEFF12,
	COEFF13,
	COEFF14,
	COEFF15,
};

enum class Hv_Sel : uint8_t {
	LVSIG_IN	= 0,
	HVAIP_HVAIN	= 1,
	LV			= 0,
	HV			= 1,
};

enum class Lvsig_In : uint8_t {
	REF2_REF2		= 0,
	GPIO0_GPIO1,
	REFCoarse_REF2,
	VADD_REF2,
	VHDD_REF2,
	REF2_VHSS,
};

enum class Adc_Sinc : uint8_t {
	bypass	= 0,
	SINC1,
	SINC2,
	SINC3,
	SINC4,
};

enum class Ch_Delay : uint8_t {
	_0	= 0,
	_2,
	_4,
	_6,
	_8,
	_10,
	_12,
	_14,
	_16,
	_18,
	_20,
	_28,
	_38,
	_40,
	_42,
	_56,
	_64,
	_76,
	_90,
	_128,
	_154,
	_178,
	_204,
	_224,
	_256,
	_358,
	_512,
	_716,
	_1024,
	_1664,
	_3276,
	_7680,
	_19200,
	_23040,
};

enum class Adc_Normal_Setting : bool {
	NORMAL	= 0,
	SINGLE,
	};

enum class Adc_Filter_Reset : bool {
	HOLD	= 0,
	RESET,
};
	
enum class Viex_Vi : bool {
	VOLTAGE	= 0,
	CURRENT,
};

enum class Viex_Pol : bool {
	POSITIVE	= 0,
	NEGATIVE,
};

enum class Viex_Mag : uint8_t {
	_0V		= 0,
	_6mV,
	_12mV,
	_23mV,
	_47mV,
	_94mV,
	_188mV,
	_375mV,
	_750mV,
	_1_5V,
	_2_25V,
	_3V,
	_4_5V,
	_6V,
	_9V,
	_12V,
	_0A		= 0,
	_977nA,
	_2uA,
	_3_9uA,
	_7_8uA,
	_15_6uA,
	_31_3uA,
	_62_5uA,
	_125uA,
	_250uA,
	_375uA,
	_500uA,
	_750uA,
	_1mA,
	_1_5mA,
	_2mA,
};

enum class Viex_Aip_En : uint8_t {
	none	= 0,
	AI1P,
	AI2P,
	AI3P,
	AI4P,
};

enum class Viex_Ain_En : uint8_t {
	none	= 0,
	AI1N,
	AI2N,
	AI3N,
	AI4N,
};


class LogicalChannel
{
public:
	Hv_Aip				HV_AIP;
	Hv_Ain				HV_AIN;
	Ch_Gain				CH_GAIN;
	Hv_Sel				HV_SEL;
	Lvsig_In			LVSIG_IN;
	bool				TCC_OFF;
	
	Ch_Gain				CH_CAL_GAIN_OFFSET;
	uint8_t				CH_THRS;
	uint8_t				ADC_DATA_RATE;
	Adc_Sinc			ADC_SINC;
	
	Ch_Delay			CH_DELAY;
	Adc_Normal_Setting	ADC_NORMAL_SETTLING;
	Adc_Filter_Reset	ADC_FILTER_RESET;
	bool				CH_CHOP;
	
	Viex_Vi				VIEX_VI;
	Viex_Pol			VIEX_POL;
	Viex_Mag			VIEX_MAG;
	bool				VEXC_EN;
	bool				OPEN_DET_CURRENT;
	bool				VIEX_CHOP;
	Viex_Aip_En			VIEX_AIP_EN;
	Viex_Ain_En			VIEX_AIN_EN;
	
	uint8_t				lc_num;

	LogicalChannel( uint8_t logical_channel_number ) :
		HV_AIP( Hv_Aip::internal_GND ),
		HV_AIN( Hv_Ain::internal_GND ),
		CH_GAIN( Ch_Gain::_0_2 ),
		HV_SEL( Hv_Sel::HVAIP_HVAIN ),
		LVSIG_IN( Lvsig_In::REF2_REF2 ),
		TCC_OFF( true ),
		CH_CAL_GAIN_OFFSET( Ch_Gain::_0_2 ),
		CH_THRS( 0 ),
		ADC_DATA_RATE( 0 ),
		ADC_SINC( Adc_Sinc::SINC4 ),
		CH_DELAY( Ch_Delay::_512 ),
		ADC_NORMAL_SETTLING( Adc_Normal_Setting::SINGLE ),
		ADC_FILTER_RESET( Adc_Filter_Reset::HOLD ),
		CH_CHOP( false ),
		VIEX_VI( Viex_Vi::VOLTAGE ),
		VIEX_POL( Viex_Pol::POSITIVE ),
		VIEX_MAG( Viex_Mag::_1_5V ),
		VEXC_EN( false ),
		OPEN_DET_CURRENT( false ),
		VIEX_CHOP( false ),
		VIEX_AIP_EN( Viex_Aip_En::none ),
		VIEX_AIN_EN( Viex_Ain_En::none ),
		lc_num( logical_channel_number )
	{};
	
	void update( void )
	{
		uint16_t	cc[ 4 ];
		
		cc[ 0 ]	= 	  (uint16_t)HV_AIP				<< 12 
					| (uint16_t)HV_AIN				<< 8 
					| (uint16_t)CH_GAIN				<< 5 
					| (uint16_t)HV_SEL				<< 4 
					| (uint16_t)LVSIG_IN			<< 1 
					| (uint16_t)TCC_OFF				<< 0;
		
		cc[ 1 ]	= 	  (uint16_t)CH_CAL_GAIN_OFFSET	<< 12 
					| (uint16_t)CH_THRS				<< 8 
					| (uint16_t)ADC_DATA_RATE		<< 3 
					| (uint16_t)ADC_SINC			<< 0;
		
		cc[ 2 ]	= 	  (uint16_t)CH_DELAY			<< 10 
					| (uint16_t)ADC_NORMAL_SETTLING	<< 9 
					| (uint16_t)ADC_FILTER_RESET	<< 8 
					| (uint16_t)CH_CHOP				<< 7;
		
		cc[ 3 ]	= 	  (uint16_t)VIEX_VI				<< 15 
					| (uint16_t)VIEX_POL			<< 14 
					| (uint16_t)VIEX_MAG			<< 10 
					| (uint16_t)VEXC_EN				<< 9 
					| (uint16_t)OPEN_DET_CURRENT	<< 8 
					| (uint16_t)VIEX_CHOP			<< 6
					| (uint16_t)VIEX_AIP_EN			<< 3
					| (uint16_t)VIEX_AIN_EN			<< 0;
		
		afe.open_logical_channel( lc_num, cc[ 0 ], cc[ 1 ], cc[ 2 ], cc[ 3 ] );
	};
};



void drdy_callback( void )
{
	afe.read( dv );
	conversion_done	= true;
}

int main( void )
{
	printf( "***** Hello, NAFE13388 UIM board! *****\r\n" );

	spi.frequency( 1'000'000 );
	spi.mode( 1 );

	afe.begin();
	afe.blink_leds();

	uint64_t	sn	= afe.serial_number();

	printf( "part number   = %04lX (revision: %01X)\r\n", afe.part_number(), afe.revision_number() );
	printf( "serial number = %06lX%06lX\r\n", (uint32_t)(sn >> 24), (uint32_t)sn & 0xFFFFFF );	//	to use NewlibNano
	printf( "die temperature = %f℃\r\n", afe.temperature() );

	RegVct	registers	= { PN2, PN1, PN0, SERIAL1, SERIAL0, DIE_TEMP, SYS_CONFIG0, SYS_STATUS0 };
	reg_dump( registers );

#if 1
	constexpr uint16_t	cc0	= 0x0010;
	constexpr uint16_t	cc1	= 0x007C;
	constexpr uint16_t	cc2	= 0x4C00;
	constexpr uint16_t	cc3	= 0x0000;

	for (  auto i = 0; i < n_lc / 2; i++ )
	{
		afe.open_logical_channel(  i * 2 + 0, cc0 | (i + 1) << 12 | 7       << 8, cc1, cc2, cc3 );
		afe.open_logical_channel(  i * 2 + 1, cc0 | 7       << 12 | (i + 1) << 8, cc1, cc2, cc3 );
	}
#else
	
	LogicalChannel	lc[ 8 ]	= {
		LogicalChannel( 0 ),
		LogicalChannel( 1 ),
		LogicalChannel( 2 ),
		LogicalChannel( 3 ),
		LogicalChannel( 4 ),
		LogicalChannel( 5 ),
		LogicalChannel( 6 ),
		LogicalChannel( 7 ),
	};
	
	lc[ 0 ].HV_AIP	= Hv_Aip::AI1P;
	lc[ 0 ].HV_AIN	= Hv_Ain::AICOM;

	lc[ 1 ].HV_AIP	= Hv_Aip::AICOM;
	lc[ 1 ].HV_AIN	= Hv_Ain::AI1N;

	lc[ 2 ].HV_AIP	= Hv_Aip::AI2P;
	lc[ 2 ].HV_AIN	= Hv_Ain::AICOM;

	lc[ 3 ].HV_AIP	= Hv_Aip::AICOM;
	lc[ 3 ].HV_AIN	= Hv_Ain::AI2N;

	lc[ 4 ].HV_AIP	= Hv_Aip::AI3P;
	lc[ 4 ].HV_AIN	= Hv_Ain::AICOM;

	lc[ 5 ].HV_AIP	= Hv_Aip::AICOM;
	lc[ 5 ].HV_AIN	= Hv_Ain::AI3N;

	lc[ 6 ].HV_AIP	= Hv_Aip::AI4P;
	lc[ 6 ].HV_AIN	= Hv_Ain::AICOM;

	lc[ 7 ].HV_AIP	= Hv_Aip::AICOM;
	lc[ 7 ].HV_AIN	= Hv_Ain::AI4N;
	
	for ( auto&& lc_i: lc )
	{
		lc_i.HV_SEL					= Hv_Sel::HVAIP_HVAIN;
		lc_i.ADC_DATA_RATE			= 15;
		lc_i.ADC_SINC				= Adc_Sinc::SINC4;
		lc_i.CH_DELAY				= Ch_Delay::_76;
		lc_i.ADC_NORMAL_SETTLING	= Adc_Normal_Setting::NORMAL;
		lc_i.ADC_FILTER_RESET		= Adc_Filter_Reset::HOLD;
		lc_i.update();
	}
#endif
	
	printf( "\r\nenabled logical channel(s) %2d\r\n", afe.enabled_logical_channels() );
	logical_ch_config_view();

	afe.set_DRDY_callback( drdy_callback );	//	set callback function for when DRDY detected
	afe.DRDY_by_sequencer_done( true );		//	generate DRDY at all logical channel conversions are done

	afe.start_continuous_conversion();

	while ( true )
	{
		if ( conversion_done )
		{
			conversion_done	= false;

			int i = 0;
			for ( auto&& v: dv )
			{
				printf( ">ch%d: %10.8lf\r\n", i, afe.raw2v( i, v ) );
				i++;
			}

			printf( "\r\n" );
		}
	}
}
