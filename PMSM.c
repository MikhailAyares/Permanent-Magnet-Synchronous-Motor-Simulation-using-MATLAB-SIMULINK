#define S_FUNCTION_LEVEL 2 
#define S_FUNCTION_NAME  PMSM                    
#include "simstruc.h"                                       
#include <math.h>

#define U(element) (*uPtrs[element]) /*Pointer to Input Port*/   

static void mdlInitializeSizes(SimStruct *S){                   
  ssSetNumContStates(S, 4);                                 
  ssSetNumDiscStates(S, 0); 

  if (!ssSetNumInputPorts(S, 1)) return;                      
  ssSetInputPortWidth(S, 0, 4);                              
  ssSetInputPortDirectFeedThrough(S, 0, 0);                   
  
  if (!ssSetNumOutputPorts(S, 1)) return;                    
  ssSetOutputPortWidth(S, 0, 5);                            
  
  ssSetNumSampleTimes(S, 1);                              
  ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
} 

static void mdlInitializeSampleTimes(SimStruct *S){           
  ssSetSampleTime(S, 0, CONTINUOUS_SAMPLE_TIME);                             
  ssSetOffsetTime(S, 0, 0.0);
}                              
                   
#define MDL_INITIALIZE_CONDITIONS                    
static void mdlInitializeConditions(SimStruct *S){              
  real_T *X0 = ssGetContStates(S);                    
  X0[0] = 0.0; // id
  X0[1] = 0.0; // iq
  X0[2] = 0.0; // Wm 
  X0[3] = 0.0; // theta_e 
}                       

static void mdlOutputs(SimStruct *S, int_T tid){               
  real_T *Y = ssGetOutputPortRealSignal(S,0);              
  real_T *X = ssGetContStates(S);                     
  
  real_T p = 2.0; 
  real_T psi_f = 0.073; 
  real_T Te = 1.5 * p * psi_f;
  
  Y[0] = X[2]; // W_act 
  Y[1] = X[0]; // Actual id
  Y[2] = X[1]; // Actual iq
  Y[3] = X[3]; // Sudut rotor (theta_e)
  Y[4] = Te * X[1]; 
}                                         

#define MDL_DERIVATIVES                                    
static void mdlDerivatives(SimStruct *S) {              
  real_T *dx = ssGetdX(S);               
  real_T *X = ssGetContStates(S);                    
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   

  real_T Rs = 0.17;           
  real_T Ls = 0.00075;        
  real_T psi_f = 0.073;       
  real_T J = 0.01;           
  real_T B = 0.001;           
  real_T p = 2.0;             
  real_T SQRT3 = 1.73205081;

  real_T id = X[0];
  real_T iq = X[1];
  real_T Wm = X[2];
  real_T theta_e = X[3];

  real_T Va = U(0);
  real_T Vb = U(1);
  real_T Vc = U(2);
  real_T T_load = U(3);

  // (Clarke & Park Transform)
  real_T V_alpha = (2.0/3.0) * (Va - 0.5*Vb - 0.5*Vc);
  real_T V_beta  = (2.0/3.0) * ((SQRT3/2.0)*Vb - (SQRT3/2.0)*Vc);
  
  real_T Vd = V_alpha * cos(theta_e) + V_beta * sin(theta_e);
  real_T Vq = -V_alpha * sin(theta_e) + V_beta * cos(theta_e);

  // Persamaan Diferensial Listrik Motor (di_d/dt dan di_q/dt)
  dx[0] = (Vd - Rs * id + p * Wm * Ls * iq) / Ls;
  dx[1] = (Vq - Rs * iq - p * Wm * Ls * id - p * Wm * psi_f) / Ls;

  // Persamaan Torsi Elektromagnetik
  real_T Te = 1.5 * p * psi_f * iq;

  // Persamaan Diferensial Mekanik (dWm/dt)
  dx[2] = (Te - T_load - B * Wm) / J;

}                         

static void mdlTerminate(SimStruct *S)                       
{ } 

#ifdef  MATLAB_MEX_FILE                              
#include "simulink.c"      
#else                                                    
#include "cg_sfun.h"   
#endif