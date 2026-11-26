/*
 * robot_config.h
 *
 *  Created on: 10 nov 2026
 *      Author: uliss
 */

#ifndef ROBOT_CONFIG_H_
#define ROBOT_CONFIG_H_

#define PERIODO_MS 25

/*Conversiones de unidades*/
#define DEG_TO_RAD 0.01745329252f
#define RAD_TO_DEG 57.2957795f

/*Periodos de muestreo*/
#define TS_PD ((float)PERIODO_MS * 0.001f) //0.025
#define TS_PI (2.0f * TS_PD) //PI corre cada dos ticks

/*Ganancias*/
//Ganancias originales
#define KP_E (-123.0f)
#define KD_E (-25.0f)

#define KP_V (-24.0f) 	//(-22.0f) ganancias para mejorar la estabilidad en el movimiento
#define KI_V (-4.0f)	//(-7.0f)  ganancias para mejorar la estabilidad en el movimiento

//Ganancias para diferentes estados
//Marginalmente estable
#define KP_E_OSC (-115.0f)//(-100.0f)
#define KD_E_OSC (-17.0f)//(-22.0f)

#define KP_V_OSC (-16.0f)//(-18.0f)
#define KI_V_OSC (-13.0f)//(-3.5f)

//Oscilatorio (subamortiguado)
#define KP_E_OTRO (-110.0f)
#define KD_E_OTRO (-12.0f)

#define KP_V_OTRO (-14.0f)
#define KI_V_OTRO (-11.0f)

//Sin integral
/*#define KP_E (-123.0f)
#define KD_E (-25.0f)

#define KP_V (-22.0f)
#define KI_V (-0.0f)*/

//Solo angulo sin posicion
/*#define KP_E (-123.0f)
#define KD_E (-25.0f)

#define KP_V (-0.0f)
#define KI_V (-0.0f)*/

/*Limites*/
#define TAU_LIM_TOTAL 9.0f

/*Referencias*/
#define VEL_MAX_REF 0.4f //velocidad maxima
#define ACEL_REF 0.1f//0.05f //rampa de la referencia

/*Rampa de corriente*/
#define torque_slope 300

/*Giro*/
#define TAU_GIRO 0.3f
#define VEL_MAX_GIRO 0.2f

#endif /* ROBOT_CONFIG_H_ */
