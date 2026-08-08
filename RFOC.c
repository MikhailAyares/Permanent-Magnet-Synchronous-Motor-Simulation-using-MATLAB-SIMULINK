#define S_FUNCTION_LEVEL 2 
#define S_FUNCTION_NAME  RFOC                     
#include "simstruc.h"                                       
#include <math.h>

#define U(element) (*uPtrs[element]) /*Pointer to Input Port*/   

static void mdlInitializeSizes(SimStruct *S){                   
  ssSetNumDiscStates(S, 2);                                 
  if (!ssSetNumInputPorts(S, 1)) return;                      

  ssSetInputPortWidth(S, 0, 4);                              
  ssSetInputPortDirectFeedThrough(S, 0, 1);                   
  ssSetInputPortOverWritable(S, 0, 1);                       
  
  if (!ssSetNumOutputPorts(S, 1)) return;                     
  ssSetOutputPortWidth(S, 0, 2);                            
  ssSetNumSampleTimes(S, 1);                              

  ssSetOptions(S, (SS_OPTION_EXCEPTION_FREE_CODE     
          | SS_OPTION_DISCRETE_VALUED_OUTPUT));
} 

static void mdlInitializeSampleTimes(SimStruct *S){           
  ssSetSampleTime(S, 0, 0.000125);                             
  ssSetOffsetTime(S, 0, 0.0);
}                              
                   
#define MDL_INITIALIZE_CONDITIONS                    
static void mdlInitializeConditions(SimStruct *S){              
  real_T   *X0 = ssGetRealDiscStates(S);                    
  int_T    nXStates = ssGetNumDiscStates(S);                
  int_T i;                                                

  for (i=0; i < nXStates; i++) {                            
      X0[i] = 0.0; 
  } 
}                       

static void mdlOutputs(SimStruct *S, int_T tid){               
  real_T   *Y = ssGetOutputPortRealSignal(S,0);              
  real_T   *X = ssGetRealDiscStates(S);                     
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   
  
  real_T Kp, id_ref, iq_ref, id_act, iq_act, theta_e;
  real_T err_id, err_iq, Vd, Vq, V_alpha, V_beta;
  real_T U_MAX = 157; 

  Kp = 2.35;

  id_ref  = 0.0; 
  iq_ref  = U(0); 
  id_act  = U(1); 
  iq_act  = U(2); 
  theta_e = U(3);

  err_id = id_ref - id_act;
  err_iq = iq_ref - iq_act;

  Vd = (Kp * err_id) + X[0]; 
  Vq = (Kp * err_iq) + X[1];

  if(Vd > U_MAX) Vd = U_MAX; else if(Vd < -U_MAX) Vd = -U_MAX;
  if(Vq > U_MAX) Vq = U_MAX; else if(Vq < -U_MAX) Vq = -U_MAX;

  // Inverse Park Transform
  V_alpha = Vd * cos(theta_e) - Vq * sin(theta_e);
  V_beta  = Vd * sin(theta_e) + Vq * cos(theta_e);

  Y[0] = V_alpha; 
  Y[1] = V_beta;  
}                                         

#define MDL_UPDATE                                    
static void mdlUpdate(SimStruct *S, int_T tid) {              
  real_T    *X = ssGetRealDiscStates(S);                    
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   

  real_T dt = 0.000125;                                   
  real_T U_MAX = 157;
  real_T Ki, id_ref, iq_ref, id_act, iq_act;
  real_T err_id, err_iq, int_id_new, int_iq_new;   

  Ki = 534.0;
  id_ref = 0.0;   
  iq_ref = U(0);                    
  id_act = U(1); 
  iq_act = U(2); 

  err_id = id_ref - id_act;
  err_iq = iq_ref - iq_act;
  
  int_id_new = X[0] + (Ki * dt * err_id);               
  int_iq_new = X[1] + (Ki * dt * err_iq);                   
  
  if( int_id_new >= U_MAX ) int_id_new = U_MAX;    
  if( int_id_new <= -U_MAX ) int_id_new = -U_MAX;   
  if( int_iq_new >= U_MAX ) int_iq_new = U_MAX;    
  if( int_iq_new <= -U_MAX ) int_iq_new = -U_MAX;

  X[0] = int_id_new;  
  X[1] = int_iq_new;
}                         

static void mdlTerminate(SimStruct *S)                       
{ } 

#ifdef  MATLAB_MEX_FILE                              
#include "simulink.c"      
#else                                                    
#include "cg_sfun.h"   
#endif