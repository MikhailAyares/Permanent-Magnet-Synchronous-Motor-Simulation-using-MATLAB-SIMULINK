#define S_FUNCTION_LEVEL 2 
#define S_FUNCTION_NAME  SVPWM                    
#include "simstruc.h"                                       
#include <math.h>

#define U(element) (*uPtrs[element]) /*Pointer to Input Port*/   

static void mdlInitializeSizes(SimStruct *S){                   
  ssSetNumDiscStates(S, 0);                                 
  
  if (!ssSetNumInputPorts(S, 1)) return;                      
  ssSetInputPortWidth(S, 0, 2);                              
  ssSetInputPortDirectFeedThrough(S, 0, 1);                   
  ssSetInputPortOverWritable(S, 0, 1);                       
  
  if (!ssSetNumOutputPorts(S, 1)) return;                     
  ssSetOutputPortWidth(S, 0, 3);                            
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

}                       

static void mdlOutputs(SimStruct *S, int_T tid){               
  real_T   *Y = ssGetOutputPortRealSignal(S,0);              
  InputRealPtrsType uPtrs = ssGetInputPortRealSignalPtrs(S,0);   
  
  real_T V_alpha, V_beta;
  real_T V_a, V_b, V_c;
  real_T V_max, V_min, V_offset;
  real_T SQRT3 = 1.73205081;

  V_alpha = U(0); 
  V_beta  = U(1); 

  V_a = V_alpha;
  V_b = -0.5 * V_alpha + (SQRT3 / 2.0) * V_beta;
  V_c = -0.5 * V_alpha - (SQRT3 / 2.0) * V_beta;

  V_max = V_a;
  if(V_b > V_max) V_max = V_b;
  if(V_c > V_max) V_max = V_c;
  V_min = V_a;
  if(V_b < V_min) V_min = V_b;
  if(V_c < V_min) V_min = V_c;
  V_offset = -(V_max + V_min) / 2.0;

  Y[0] = V_a + V_offset; 
  Y[1] = V_b + V_offset; 
  Y[2] = V_c + V_offset; 
}                                         

#define MDL_UPDATE                                    
static void mdlUpdate(SimStruct *S, int_T tid) {              
  
}                         

static void mdlTerminate(SimStruct *S)                       
{ } 

#ifdef  MATLAB_MEX_FILE                              
#include "simulink.c"      
#else                                                    
#include "cg_sfun.h"   
#endif