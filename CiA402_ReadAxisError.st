/*********************************************************************************** 
*                       CiA402_ReadAxisError
*
*   This function block reports the last known Alarm code for a CiA-402 axis.
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)
R_TRIG_Exe(CLK:=Execute);


// This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)
// IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error));


(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Exe.Q THEN
    Step                := 10;
    BusError            := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
    TimeoutError        := False;
    ReadErrorCode_Exe   := False;
    ReadError           := False;
    StationAddress          := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress          := WORD#16#1;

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
    // NA - The axis can be in any mode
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
    /* 
    IF ... THEN 
        ModeError := True;
    END_IF;
    */

    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // NA - Motion can be in progress 
    /*
    IF ... THEN
        MotionError     := True;
    END_IF;
    */

    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    
    //NA - there are no inputs to validate
    /*
    IF ... THEN
        InputError := True;
    END_IF;
    */ 
 	
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND(BusError OR StateError OR ModeError OR MotionError OR InputError
            OR ReadError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)
IF iActive AND NOT(Error) THEN
    CASE Step OF
        
        10: // Read the value in register 603F
            ReadErrorCode_Exe := TRUE;
            
            IF ReadErrorCode_Done THEN
                DriveAlarmID := ErrorCode;
                DriveAlarmIDhex := to_word(DriveAlarmID);
                Step := 20;
            END_IF;

           If ReadErrorCode_Error THEN
                ReadError          := True;
                Step := 999;
            End_if;
                         
        20: // Write outputs
            Complete := TRUE;
                    
    END_CASE;
    
ELSE
	IF NOT(iActive) THEN(*  Clear Your Outputs Here when disabled  *)
    	Step               := 0;
    	Complete           := FALSE;
        ReadErrorCode_Exe  := False;
    	DriveAlarmID       := UINT#0;
    	DriveAlarmIDhex    := WORD#0;
    	ErrorID            := UINT#0;
    END_IF;
 
END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Functions         ***************************************************************)
(*********************************************************************************************************************************************)
Y_EC_COE_SdoRead1(Record := ErrorCode, Execute := ReadErrorCode_Exe , NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#603F, Subindex := BYTE#0, MaxLength := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done => ReadErrorCode_Done, 
    Busy => ReadErrorCode_Busy, 
    Error => ReadErrorCode_Error, 
    ErrorID => ReadErrorCode_ErrorID);

(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)
IF Error THEN
    IF BusError             THEN ErrorID := UINT#4414; END_IF;
    IF StateError           THEN ErrorID := UINT#102; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ModeError            THEN ErrorID := UINT#103; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF MotionError          THEN ErrorID := UINT#104; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF InputError           THEN ErrorID := UINT#105; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF ReadError            THEN ErrorID := ReadErrorCode_ErrorID; END_IF;
            
ELSE
	ErrorID := UINT#0; 
END_IF;


(*********************************************************************************************************************************************)
(**************************************************          Busy Handling Section         ***************************************************)
(*********************************************************************************************************************************************)
Busy := Execute AND NOT (Done OR Error);


(*********************************************************************************************************************************************)
(*****************************************************          Set Done Output         ******************************************************)
(*********************************************************************************************************************************************)
Done := Complete OR (Execute AND Done);