/*********************************************************************************** 
*                       CiA402_Power
*
*   This function block enables power to the motor for a CiA-402 axis.
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)

R_TRIG_Enable(CLK := Enable);

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Enable) AND NOT(iActive) THEN RETURN; END_IF;



iActive:= Enable OR Error;  	(*  This keeps the function executing while enable held on or an internal state is still busy  *)

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Enable.Q THEN
    Step                := 10;
    BusError            := False;
    DeviceError         := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
 
    //---------- State Check -------------
    //---------------------------------------------------
    // Device must be in the SwitchedOn state before it can be energized
    IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#SwitchedOn THEN
        StateError  := True;
    
    END_IF;

    //---------- Mode Check -------------
    //---------------------------------------------------
    // The axis must be in a Mode that allows operation, or Not in a mode that prohibits operation
    /*
        CiA-402 Modes and Mode Numbers
        
        0   - No mode change or no mode assigned
        1   - Profile Position (PP)
        2   - Reserved (continue previous mode)
        3   - Profile Velocity Mode (PV)
        4   - Torque Profile (TQ)
        5   - n/a
        6   - Homing (HM)
        7   - Interpolated Position (IP) 
        8   - Cyclic Sync Position (CSP). This is the DEFAULT MODE for Yaskawa Servos
        9   - Cyclic Sync Velocity (CSV)
        10  - Cyclic Sync Torque    (CST)
    */
    // n/a Device can be energized while in any mode
   /*
    IF ... THEN
        ModeError := True;
    END_IF;
    */ 


    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // n/a the State check already verifies that the axis is not currently energized and therefore, not in motion
   /*
    IF ... THEN
        MotionError := True;
    END_IF;
    */ 


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    /*
    IF ... THEN
        InputError := True;
    END_IF;
    */ 
        
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := Enable AND (BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************) 
      
// Power On   
IF Enable AND NOT (Error) THEN
    CASE Step OF
    
        10: //Energize the device in Profile Position Mode - the mode used by the other positioning FBs. 
            //Set Target to Current Position or the axis may jump
            //Until other commands are executed, the axis will stay in its current position.
            CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Req     := CiA402_OPmode#ProfilePosition;
            CiA402_Axis.AxisInfo.Position.Commanded             := CiA402_Axis.AxisInfo.Position.Actual;
            
            IF CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#ProfilePosition THEN
                Step := 20;
            END_IF;
                            
        20: //Energize the device
            CiA402_Axis.AxisInfo_CiA402.FBCmd.ServoOn   := True;
            
            IF Status THEN
                Step := 30;
            END_IF;
         
         30: //Monitor for leaving enabled state unexpectedly
            IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
                CiA402_Axis.AxisInfo_CiA402.FBCmd.ServoOn   := False;
                StateError  := True;
                Step        := 999; // User will have to re-toggle the Enable input
            
            END_IF;
    
    END_CASE;
    
ELSE
    CiA402_Axis.AxisInfo_CiA402.FBCmd.ServoOn   := False;
 
END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)


IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414;  END_IF;
    IF DeviceError          THEN ErrorID := UINT#101;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF StateError           THEN ErrorID := UINT#102;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105;   END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
ELSE
	ErrorID := UINT#0; 
END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Status Handling Section         *************************************************)
(*********************************************************************************************************************************************)

Status := (CiA402_Axis.AxisInfo_CiA402.State = CiA402_StateModel#Enabled) AND NOT(Error);

(*********************************************************************************************************************************************)
(**************************************************          Busy Handling Section         ***************************************************)
(*********************************************************************************************************************************************)

Busy := Enable AND NOT (Status OR Error);

(*********************************************************************************************************************************************)
(**************************************************          Active Handling Section         *************************************************)
(*********************************************************************************************************************************************)

Active := Enable AND NOT(Busy) AND NOT(Error);

