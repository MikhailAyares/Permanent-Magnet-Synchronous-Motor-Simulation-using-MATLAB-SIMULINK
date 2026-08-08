#define S_FUNCTION_LEVEL 2 
#define S_FUNCTION_NAME  FW_VAR                     
#include "simstruc.h"                                       
#include <math.h>

#define U(element) (*uPtrs[element]) 
#define PI 3.14159265358979323846

static void mdlInitializeSizes(SimStruct *S){                   
  ssSetNumDiscStates(S, 3); 
  if (!ssSetNumInputPorts(S, 1)) return;                      
  ssSetInputPortWidth(S, 0, 7);                              
  ssSetInputPortDirectFeedThrough(S, 0, 1);                   
  ssSetInputPortOverWritable(S, 0, 1);                       
  if (!ssSetNumOutputPorts(S, 1)) return;                    
  ssSetOutputPortWidth(S, 0, 3);                            
  ssSetNumSampleTimes(S, 1);                              
  ssSetOptions(S, (SS_OPTION_EXCEPTION_FREE_CODE | SS_OPTION_DISCRETE_VALUED_OUTPUT));
} 

static void mdlInitializeSampleTimes(SimStruct *S){           
  ssSetSampleTime(S, 0, 0.000125);                             
  ssSetOffsetTime(S, 0, 0.0);
}                              
                   
#define MDL_INITIALIZE_CONDITIONS                    
static void mdlInitializeConditions(SimStruct *S){              
  real_T *X = ssGetRealDiscStates(S);                    
  X[0] = 1.74; 
  X[1] = 0.0;  
  X[2] = 0.0;  
}                       

static void mdlOutputs(SimStruct *S, int_T tid){               
  real_T   *Y = ssGetOutputPortRealSignal(S,0);              
  real_T   *X = ssGetRealDiscStates(S);                     
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   
  
  real_T id_act  = U(2); 
  real_T Wm      = U(3); 
  real_T theta_e = U(4);
  real_T omega_e = 2.0 * Wm; 
  real_T t = ssGetT(S);
  real_T Kp_damp = U(5); 
  real_T dt = 0.000125;
  real_T psi_f = 0.073; 
  real_T E_back = fabs(omega_e) * psi_f;
  real_T U_lim_base = 157.0; 
  real_T threshold_fw = 0.95 * U_lim_base; 
  
  real_T fw_flag = 0.0;
  if (E_back >= threshold_fw) {
      fw_flag = 1.0; 
  }

  real_T omega_g = 100.0 * PI; 
  real_T U2 = 1.5;             
  real_T H1 = 0.2 * (PI / 180.0); 
  real_T H2 = 0.2 * (PI / 180.0); 
  
  real_T delta_u = U2 * sin(2.0 * omega_g * t);
  real_T U_LIM_disturbed = U_lim_base + delta_u; 
  
  real_T delta_gamma = 0.0;
  if (t > 4.0) { 
      delta_gamma = (H1 * sin(omega_e * t)) + (H2 * sin(2.0 * omega_g * t));
  }
  

  real_T sgn_w = (omega_e >= 0.0) ? 1.0 : -1.0;
  real_T omega_h = U(6) * PI; 
  real_T alpha = 1.0 / (1.0 + (omega_h * dt)); 
  
  real_T x_k = id_act * sgn_w * Kp_damp; 
  real_T x_k_min_1 = X[1];               
  real_T y_k_min_1 = X[2];               
  
  real_T gamma_2 = (alpha * y_k_min_1) + (alpha * (x_k - x_k_min_1));
  real_T gamma_total = X[0] + gamma_2 + delta_gamma; 
  
  real_T gamma_max = 2.44; 
  real_T gamma_min = 1.5708; 

  if (gamma_total > gamma_max) gamma_total = gamma_max; 
  if (gamma_total < gamma_min) gamma_total = gamma_min;

  real_T Vd = U_LIM_disturbed * cos(gamma_total); 
  real_T Vq = U_LIM_disturbed * sin(gamma_total); 
  
  Y[0] = Vd * cos(theta_e) - Vq * sin(theta_e); 
  Y[1] = Vd * sin(theta_e) + Vq * cos(theta_e); 
  Y[2] = fw_flag; 
}                                         

#define MDL_UPDATE                                    
static void mdlUpdate(SimStruct *S, int_T tid) {              
  real_T    *X = ssGetRealDiscStates(S);                    
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   
  real_T dt = 0.000125; 
  
  real_T iq_ref = U(0);
  real_T iq_act = U(1); 
  real_T id_act = U(2); 
  real_T Wm     = U(3); 
  real_T omega_e = 2.0 * Wm; 
  real_T Kp_damp = U(5); 
  
  real_T I_MAX = 17.2;
  real_T iq_ref_limited = iq_ref;
  if (iq_ref_limited > I_MAX) iq_ref_limited = I_MAX;
  if (iq_ref_limited < -I_MAX) iq_ref_limited = -I_MAX;

  real_T Ki_gamma = 3.3;      
  real_T gamma_max = 2.44; 
  real_T gamma_min = 1.5708;

  real_T psi_f = 0.073; 
  real_T E_back = fabs(omega_e) * psi_f;
  real_T threshold_fw = 0.95 * 157.0; 
  
  // UPDATE MEMORI 
  if (E_back < threshold_fw) {
      X[0] = 1.74; 
      X[1] = 0.0; 
      X[2] = 0.0; 
  } else {
      // Update Integrator (gamma_1)
      real_T err_iq = iq_ref_limited - iq_act;
      real_T g1_new = X[0] + (Ki_gamma * dt * err_iq);
      if (g1_new > gamma_max) g1_new = gamma_max; 
      if (g1_new < gamma_min) g1_new = gamma_min;
      X[0] = g1_new;
      
      // Update Memori HPF
      real_T sgn_w = (omega_e >= 0.0) ? 1.0 : -1.0;
      real_T omega_h = U(6) * PI; 
      real_T alpha = 1.0 / (1.0 + (omega_h * dt));
      
      real_T x_k = id_act * sgn_w * Kp_damp;
      real_T x_k_min_1 = X[1];
      real_T y_k_min_1 = X[2];
      real_T gamma_2 = (alpha * y_k_min_1) + (alpha * (x_k - x_k_min_1));
      
      X[1] = x_k;     // x[k-1] 
      X[2] = gamma_2; // y[k-1] 
  }
}                         

static void mdlTerminate(SimStruct *S) { } 

#ifdef  MATLAB_MEX_FILE                              
#include "simulink.c"      
#else                                                    
#include "cg_sfun.h"   
#endif