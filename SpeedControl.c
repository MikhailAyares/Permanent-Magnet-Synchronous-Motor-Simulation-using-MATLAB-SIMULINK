#define S_FUNCTION_LEVEL 2 
#define S_FUNCTION_NAME  SpeedControl            
#include "simstruc.h"                                       

#define U(element) (*uPtrs[element]) /*Pointer to Input Port0*/

static void mdlInitializeSizes(SimStruct *S){
  ssSetNumDiscStates(S, 2);
  
  if (!ssSetNumInputPorts(S, 1)) return;
  ssSetInputPortWidth(S, 0, 4);
  ssSetInputPortDirectFeedThrough(S, 0, 1);
  ssSetInputPortOverWritable(S, 0, 1); 

  if (!ssSetNumOutputPorts(S, 1)) return;
  ssSetOutputPortWidth(S, 0, 1);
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
  real_T *X0 = ssGetRealDiscStates(S);
  int_T  nXStates = ssGetNumDiscStates(S);
  int_T  i; 

  for (i=0; i < nXStates; i++) {
    X0[i] = 0.0;
  }
}

static void mdlOutputs(SimStruct *S, int_T tid){               
  real_T *Y = ssGetOutputPortRealSignal(S,0);              
  real_T *X = ssGetRealDiscStates(S);                     
  Y[0] = X[1]; 
} 

#define MDL_UPDATE
static void mdlUpdate(SimStruct *S, int_T tid){
  real_T    *X = ssGetRealDiscStates(S);                    
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   

  real_T    dt = 0.000125;                                  
  real_T    Imax = 17.2;                                
  real_T    Kp = U(0); 
  real_T    Ki = U(1); 
  real_T    Wref = U(2);                
  real_T    W_act= U(3); 


  real_T    err = Wref - W_act;
  real_T    W_prv = X[0]; 

  real_T    P_term = Kp * err;
  real_T    I_term_new = W_prv + (Ki * dt * err); 

  real_T    iq_ref = P_term + I_term_new;

  if( iq_ref >= Imax ){
      iq_ref = Imax; 
      if (err > 0.0) I_term_new = W_prv; 
  }    
  else if( iq_ref <= -Imax ){
      iq_ref = -Imax; 
      if (err < 0.0) I_term_new = W_prv;
  }   

  X[0] = I_term_new;  
  X[1] = iq_ref;
}                         

static void mdlTerminate(SimStruct *S)                       
{ } 

#ifdef  MATLAB_MEX_FILE                              
#include "simulink.c"      
#else                                                    
#include "cg_sfun.h"   
#endif