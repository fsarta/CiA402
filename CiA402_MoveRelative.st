/*********************************************************************************** 
*                       CiA402_MoveRelative
*
*   This function block moves the CiA-402 axis the desired distance from the starting position in Profile Position Mode.  
*
*   By default, only the TargetPosition (607Ah) and Max Profile Velocity (607Fh) are included in the PDO mapping. 
*   If the default mapping is used, then the programmer will need to set the values for 
*   Profile Accel (6083h), Profile Decel (6084h), and Profile Velocity (6081h) separately and ahead of time via SDO Write. 
*   SDO writes can take an inconsistent amount of time to complete. 
*
*   In this example program, faster, more consistent operation was desired. Therefore, the following changes were
*   made to the PDO Mapping in 1st Receive 0x1600 PDO Mapping. Note that this product supports up to 
*   16 objects per Mapping and 2 active Maps:
*       - Removed Max Torque (6072h). This register is now set in CiA402_SetMotionOptions
*       - Removed Velocity Offset(60B1h). This is used in Cyclic Synchronous modes
*       - Removed Torque Offset(60B2h). This is used in Cyclic Synchronous modes
*       - Added Profile Velocity (6081h)
*       - Added Profile Acceleration (6083h)
*       - Added Profile Deceleration (6084h)
*       - Added Torque Slope (6087h)
*
*   Global variables were attached to these process items in the Data List.
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)
R_TRIG_Exe(CLK:=Execute);

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) AND NOT(CommandAborted) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error) AND NOT(CommandAborted));

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time
IF R_TRIG_Exe.Q THEN
    // If already in the correct mode and the motion start bit is OFF, then skip the first step
    IF (CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#ProfilePosition) AND
        (CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4 = FALSE) THEN
        
        Step := 20;
    
    ELSE
        Step := 10;
    
    END_IF;
    
    BusError            := False;
    DeviceError         := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
    StationAddress      := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress      := WORD#16#1;
    Scaler              := CiA402_Axis.AxisInfo.DriveConversion.posScale;
    AccelScaler         := Scaler / LREAL#10.0; //Units for accel/decel are in [0.01 10deg/s/s]
     

    //---------- State Check -------------
    //---------------------------------------------------
    // Must be in the Operation Enabled state to command motion
    
    IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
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
    // The Mode will be changed to Profile Position mode when this block executes. 
    /*
    IF ... THEN // A Mode change is already in progress
        ModeError := True;
   
    END_IF;
    */

    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // Do not interrupt a Homing command that is in-progress 
    // Don't start if a Halt Command or Stopping Process is active
    IF CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive OR 
        CiA402_Axis.AxisInfo_CiA402.FBCmd.Halt OR
        CiA402_Axis.AxisInfo_CiA402.FBSts.StoppingActive THEN
        MotionError     := True;
    
    END_IF;


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    
    IF (Distance * Scaler) > LREAL#2147483647.0 OR
       (Distance * Scaler) < LREAL#-2147483648.0 OR
       (Distance * Scaler) = LREAL#0.0 THEN
        InputError := True;
    END_IF;
        
    IF (Acceleration <= 0.0) OR  
          (Acceleration * AccelScaler) > LREAL#4294967295.0 THEN
        InputError := True;
    END_IF;
        
    IF (Deceleration <= 0.0) OR  
          (Deceleration * AccelScaler) > LREAL#4294967295.0 THEN
        InputError := True;
    END_IF;
  
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND(BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)
IF iActive AND NOT(Error)AND NOT(CommandAborted) THEN
    //Monitor for leaving enabled state unexpectedly
    IF CiA402_Axis.AxisInfo_CiA402.State <> CiA402_StateModel#Enabled THEN
        CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive := FALSE;
        StateError  := True;
        Step        := 999; // User will have to re-toggle the Execute input
    
    END_IF;

    CASE Step OF
        
        10: //Set Profile Position Mode with Bit4 OFF
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := False; // Must toggle this bit to start new motion
            CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Req         := CiA402_OPmode#ProfilePosition;
            
            IF CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#ProfilePosition THEN
                Step := 20;
            END_IF;
            
                        
        20: //Start the move
            CiA402_Axis.AxisInfo.Position.Commanded     := Distance;
            CiA402_Axis.AxisInfo.Velocity.Commanded     := Velocity;
            CiA402_Axis.AxisInfo.Acceleration.Commanded := Acceleration;
            CiA402_Axis.AxisInfo.Deceleration.Commanded := Deceleration;
            
            // Profile Position Control Bits
            /***************************
               Bit9    Bit5            Bit4
               0       0               0 -> 1  Buffer moves. Start after previous move is complete
               x       1               0 -> 1  Abort previous move. Starts the next positioning immediately
               1       0               0 -> 1  Blend moves. Continues with curent speed up to the current target position, then starts the
                                                next positioning
            
            Bit6: Abs/Rel. 0 = Absolute move to target position, 1 =  Relative Distance
            */
               
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4 := TRUE; // Start the move
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b5 := TRUE; // Take Immediate effect, abort any previous move. 
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b6 := TRUE; // Relative move
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b9 := FALSE; // No blending
            CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive       := TRUE;
            
            // Abort any other motion blocks in progess until this motion block takes control
            IgnoreAbort := TRUE;
            CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort := TRUE;
 

            // Profile Position Status Bits
            /***************************
            Bit10: Target Reached.          0 = not reached, 1 = reached
            Bit12: Set-Point Acknowledge.   0 = Ready for new setpoint, 1 = processing a new setpoint
            Bit13: Following Error.         0 = no following error, 1 = a following error occurred
            
            */

           
           IF ABS(Distance) <= CiA402_Axis.AxisInfo_CiA402.InPositionWindow_Cmd THEN
               IF CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b12 THEN //just wait for processing in-process
                    
                    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := FALSE; //Turn off the Motion Start bit
                    IgnoreAbort                                             := FALSE;
                    CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort                 := FALSE;
                    
                    Step := 30;
                     
                END_IF;    
            
            ELSE
               IF CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b12 AND NOT
                     CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b10 THEN //wait for movement in-process
                    
                    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := FALSE; //Turn off the Motion Start bit
                    IgnoreAbort                                             := FALSE;
                    CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort                 := FALSE;
                    
                    Step := 30;
                     
                END_IF;    
            
            END_IF;
                 

        30: //Wait for Target Reached.
            IF CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b10 AND NOT //Target reached with No Following Error
                CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b13 THEN
            
                CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive := FALSE;
                Step := 50;
                
            END_IF;
            
 
        50: //Set Done Output
            Complete   := TRUE;

    END_CASE    
ELSE
	(*  Clear Your Outputs Here when disabled  *)
	Step       :=INT#0;
	Complete   := FALSE;
	MainOpBusy := FALSE;
    //CiA402_Axis.AxisInfo_CiA402.FBSts.Active    := FALSE;
    
END_IF;


(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)
IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414; END_IF;
    IF DeviceError          THEN ErrorID := UINT#101; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF StateError           THEN ErrorID := UINT#102; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
 ELSE
	ErrorID := UINT#0; 
END_IF;


(*********************************************************************************************************************************************)
(************************************************          Set CommandAborted Output         *************************************************)
(*********************************************************************************************************************************************)
CommandAborted := iActive AND (CommandAborted OR 
                              (CiA402_Axis.AxisInfo_CiA402.FBCmd.Abort AND NOT IgnoreAbort) OR
                               CiA402_Axis.AxisInfo_CiA402.FBcmd.Stop) 
                          AND NOT Error;

(*********************************************************************************************************************************************)
(*****************************************************          Set Done Output         ******************************************************)
(*********************************************************************************************************************************************)
Done := (Complete OR (Execute AND Done)) AND NOT (Error OR CommandAborted);


(*********************************************************************************************************************************************)
(*****************************************************          Set Busy Output         ******************************************************)
(*********************************************************************************************************************************************)
Busy    := iActive AND NOT (Done OR CommandAborted OR Error);
Active  := Busy;

