/*********************************************************************************** 
*                       CiA402_SetMotionPrms
*
*   This function block sets the Motion Parameters of the CiA-402 axis to the Desired values. 
*   
*   Not all of the motion parameters are available in the default PDO maps. In addition, the
*   user will need to define certain behaviors like QuickStop Method and Halt Method. 
*   These settings are typically done in using SDO Reads and SDO Writes. 
*
*   This block will set the desired values for 
*       MaxTorque               (0x6072) UINT
*       QuickStopDeceleration   (0x6085) UDINT
*       QuickStopMethod         (0x605A) INT
*       HaltMethod              (0x605D) INT
*
*   If more real-time operation is required, then the User can add registers to the PDO
*   mapping as needed.    
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)

R_TRIG_Exe(CLK := Execute);

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error));


(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Exe.Q THEN
    Step                    := 10;
    BusError                := False;
    StateError              := False;
    ModeError               := False;
    MotionError             := False;
    InputError              := False;
    WriteError              := False;
    PrmValueTooBigError     := False;
    StationAddress          := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress          := WORD#16#1;
    ScaleFactor             := CiA402_Axis.AxisInfo.DriveConversion.posScale;
    

    //---------- State Check -------------
    //---------------------------------------------------
    // NA - The axis can be in any state
    /*
    IF ... THEN
        StateError  := True;
    END_IF;
    */
  
    //---------- Mode Check -------------
    //---------------------------------------------------
    // The axis must be in a Mode that allows operation, or Not in a mode that prohibits operation
    /*
        Supported Modes and Mode Numbers
        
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

    // NA - The axis can be in any mode
   /* 
    IF ... THEN 
        ModeError := True;
    END_IF;
    */
    

    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some function require that the motion is stopped
    
    // NA - these registers can be changed on -the-fly
    /*
    IF ... THEN
        MotionError     := True;
    
    END_IF;
    */


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    // NOTE: Supported methods may vary among devices!
   
    IF (QuickStopDecel <= LREAL#0.0) OR
        (QuickStopMethod < 0) OR
        (QuickStopMethod > 3) OR
        (HaltMethod < -3) OR
        (HaltMethod > 3) OR 
        (MaxTorque <= LREAL#0.0) THEN
        
        InputError := True;
        
    END_IF;
    
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND (BusError OR StateError OR ModeError OR MotionError OR InputError 
                    OR WriteError OR ReadError OR InputError OR PrmValueTooBigError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************) 
      
// Set User Reference Units (Register 2701, SubIndex 1 and 2)  
IF iActive AND NOT(Error) THEN
    CASE Step OF
        
        10: // Calculate the QuickStop Decel rate, check for overall range
            Scaler          := EXPT(10.0, CiA402_Axis.AxisInfo_CiA402.UnitResolution); 
            TorqueScaler    := EXPT(10.0, CiA402_Axis.AxisInfo_CiA402.UnitTorqueResolution); 
            QuickStopValue  := TO_UDINT(QuickStopDecel * Scaler);
            MaxTorqueValue  := TO_UINT(MaxTorque * TorqueScaler);
            
            MaxDecelRate        := UDINT#4294967295; // From product manual
            MaxProfileVelocity  := UDINT#4294967295; // From product manual
            MaximumTorque       := UINT#65535; // From product manual
                        
            IF (QuickStopValue > MaxDecelRate) OR 
                (MaxTorqueValue > MaximumTorque) THEN
                PrmValueTooBigError := True;
                Step := 999;
            ELSE
                Step := 20;
                
            END_IF;
            
          
        20: //Set Motion Options
            WriteParams   := True;
            
            If WriteQuickDecel_Done AND WriteQuickOptions_Done AND
                WriteHaltOptions_Done AND WriteMaxTorque_Done THEN
                WriteParams     := False;
                Step := 30;
            End_if;
            
            If WriteQuickDecel_Error OR WriteQuickOptions_Error OR
                WriteHaltOptions_Error OR WriteMaxTorque_Error THEN
                WriteError      := True;
                WriteParams     := False;
                Step := 999;
            End_if;
            

        30: //Option writing Done
            Complete        := True;
            
    END_CASE

ELSE
	IF NOT(iActive) THEN // Clear Your Outputs Here when disabled
    	Step               := 0;
    	Complete           := False;
    	WriteParams        := False;
    	ErrorID            := UINT#0;
    END_IF;
    
END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Functions         ***************************************************************)
(*********************************************************************************************************************************************)

Y_EC_COE_SdoWriteQuickDecel(Record := QuickStopValue, Execute := WriteParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#6085, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteQuickDecel_Done, 
    Busy        => WriteQuickDecel_Busy, 
    Error       => WriteQuickDecel_Error, 
    ErrorID     => WriteQuickDecel_ErrorID);

Y_EC_COE_SdoWriteQuickOptions(Record := QuickStopMethod, Execute := WriteParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#605A, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteQuickOptions_Done, 
    Busy        => WriteQuickOptions_Busy, 
    Error       => WriteQuickOptions_Error, 
    ErrorID     => WriteQuickOptions_ErrorID);

Y_EC_COE_SdoWriteHaltOptions(Record := HaltMethod, Execute := WriteParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#605D, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteHaltOptions_Done, 
    Busy        => WriteHaltOptions_Busy, 
    Error       => WriteHaltOptions_Error, 
    ErrorID     => WriteHaltOptions_ErrorID);

Y_EC_COE_SdoWriteMaxTorque(Record := MaxTorqueValue, Execute := WriteParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#6072, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteMaxTorque_Done, 
    Busy        => WriteMaxTorque_Busy, 
    Error       => WriteMaxTorque_Error, 
    ErrorID     => WriteMaxTorque_ErrorID);


(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)

IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414; END_IF;
    IF StateError           THEN ErrorID := UINT#102; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF PrmValueTooBigError  THEN ErrorID := UINT#106; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF WriteError           THEN ErrorID := UINT#107; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    
ELSE
	ErrorID := UINT#0;
	 
END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Busy Handling Section         **************************************************)
(*********************************************************************************************************************************************)

Busy := Execute AND NOT (Done OR Error);


(*********************************************************************************************************************************************)
(*****************************************************          Set Done Output         ******************************************************)
(*********************************************************************************************************************************************)

Done := Complete OR (Execute AND Done);