/*********************************************************************************** 
*                       CiA402_SetRefUnits
*
*   This function block sets the Position, Speed and Acceleration Reference Units
*   of the CiA-402 axis to the Desired value. 
*   
*   A Reference Unit is the smallest value that can be commanded and can be thought of as
*   the resolution of the User Unit. 
*   
*   The Inputs are determined by the user where:
*       Numerator   = Typically the encoder resolution of the motor [cts/rev]
*       Denominator = User Units per revolution of the output shaft ex: the pitch of a screw in [mm]
*       Resolution  = How many User Reference Units are contained in the final User Unit 
*           ex: Resolution is 1000 and User Units are [mm]. This means 1 User Ref Unit is [0.001 mm]
*       GearRatio   = Total gear ratio between the motor and the Output Shaft [motor turns/output turns]
*
*   When all writes are complete the new parameters will be saved to the device EEPROM if supported
*  
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)

R_TRIG_Exe(CLK := Execute);

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) AND NOT(CommandAborted) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error) AND NOT(CommandAborted));



(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Exe.Q THEN
    Step                    := 0;
    BusError                := False;
    DeviceError             := False;
    StateError              := False;
    ModeError               := False;
    MotionError             := False;
    InputError              := False;
    WriteError              := False;
    PrmValueOutOfRange      := False;
    PrmRatioOutOfRange      := False;
    StationAddress          := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress          := WORD#16#1;
    ScaleFactor             := CiA402_Axis.AxisInfo.DriveConversion.posScale;
    EEPROMValue             := DWORD#16#65766173; // ASCII for 'SAVE'
    

    //---------- State Check -------------
    //---------------------------------------------------
    // The axis must not be in OperationEnabled state
    IF CiA402_Axis.AxisInfo_CiA402.State = CiA402_StateModel#Enabled THEN
        StateError  := True;
    
    END_IF;
    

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

    // The scaling parameters can be set while in any mode
    CurrentMode := CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur;
    IF CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq THEN // A Mode change is already in progress
        ModeError   := True;
        
    END_IF;
    

    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some function require that the motion is stopped
    
    // Cannot set a new position while the axis is moving
    /*
    IF ... THEN
        MotionError     := True;
    
    END_IF;
    */


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
   
    // Unit Inputs used in ratios must be > 0
    IF (CiA402_Axis.AxisInfo_CiA402.UnitNumerator < 1) OR
        (CiA402_Axis.AxisInfo_CiA402.UnitDenominator < 1) OR
        (CiA402_Axis.AxisInfo_CiA402.UnitGearRatioNum < 1) OR
        (CiA402_Axis.AxisInfo_CiA402.UnitGearRatioDenom < 1) OR
        (CiA402_Axis.AxisInfo_CiA402.UnitResolution > UINT#7) THEN
        
        InputError := True;
        
    END_IF;
    
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND(BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError 
                    OR WriteError OR ReadError OR InputError OR PrmValueOutOfRange OR ErrorDuringHoming);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************) 
      
// Set User Reference Units (Register 2701, SubIndex 1 and 2)  
IF iActive AND NOT(Error) THEN
    CASE Step OF
        
        00: // Calculate the Total numerator and Denominator, check for overall range and ratio
            Scaler           := EXPT(10.0, CiA402_Axis.AxisInfo_CiA402.UnitResolution); 
            Numerator        := CiA402_Axis.AxisInfo_CiA402.UnitNumerator * CiA402_Axis.AxisInfo_CiA402.UnitGearRatioNum;
            Denominator      := CiA402_Axis.AxisInfo_CiA402.UnitDenominator * TO_UDINT(Scaler) * CiA402_Axis.AxisInfo_CiA402.UnitGearRatioDenom;
            SpeedNumerator   := Numerator;
            SpeedDenominator := Denominator;
            AccelNumerator   := Numerator; 
            AccelDenominator := Denominator / UDINT#10 * UDINT#10000; //Accel user units are [10 deg/s/s] and [x10^4 cts/s/s]

            SpeedRatio      := TO_LREAL(SpeedNumerator) / TO_LREAL(SpeedDenominator);
            MinSpeedRatio   := LREAL#1.0 / LREAL#256.0; // From product manual                                  
            MaxSpeedRatio   := LREAL#33554432.0; // From product manual
            
            AccelRatio      := TO_LREAL(AccelNumerator) / TO_LREAL(AccelDenominator);
            MinAccelRatio   := LREAL#1.0 / LREAL#256.0; // From product manual                                  
            MaxAccelRatio   := LREAL#1048576.0; // From product manual
 
            IF (Numerator > UDINT#1073741824) OR (Denominator > UDINT#1073741824) OR
                    (SpeedNumerator > UDINT#1073741823) OR (SpeedDenominator > UDINT#1073741823) OR
                    (AccelNumerator > UDINT#1073741823) OR (AccelDenominator > UDINT#1073741823) THEN
                PrmValueOutOfRange  := True;
                //Stop here
            ELSIF (SpeedRatio < MinSpeedRatio) OR (SpeedRatio > MaxSpeedRatio) OR
                    (AccelRatio < MinAccelRatio) OR (AccelRatio > MaxAccelRatio) THEN
                PrmRatioOutOfRange  := True;
                //Stop here
            ELSE
                Step := 10;
                
            END_IF;
            
          
        10: //Set Unit Parameters
            WriteUnitParams   := True;
            
            If WritePosNum_Done AND WritePosDenom_Done AND
                WriteVelNum_Done AND WriteVelDenom_Done AND
                WriteAccelNum_Done AND WriteAccelDenom_Done THEN
                WriteUnitParams   := False;
                Step := 20;
            End_if;
            
            If WritePosNum_Error THEN
                WriteError          := True;
                ErrorID             := WritePosNum_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;
            
            If WritePosDenom_Error THEN
                WriteError          := True;
                ErrorID             := WritePosDenom_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;

            If WriteVelNum_Error THEN
                WriteError          := True;
                ErrorID             := WriteVelNum_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;

            If WriteVelDenom_Error THEN
                WriteError          := True;
                ErrorID             := WriteVelDenom_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;

            If WriteAccelNum_Error THEN
                WriteError          := True;
                ErrorID             := WriteAccelNum_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;

            If WriteAccelDenom_Error THEN
                WriteError          := True;
                ErrorID             := WriteAccelDenom_ErrorID;
                WriteUnitParams     := False;
                Step := 999;
            End_if;

          
        20: //Save to EEPROM
            WriteToEEPROM   := True;
            
            If WriteEEPROM_Done THEN
                WriteToEEPROM   := False;
                Step := 30;
            End_if;
            
            If WriteEEPROM_Error THEN
                WriteError          := True;
                ErrorID             := WriteEEPROM_ErrorID;
                WriteToEEPROM       := False;
                Step := 999;
            End_if;
            
              
        30: //Reference Unit writing Done
            Complete        := True;
            PowerCycleReqd  := True;
            
            
    END_CASE

ELSE
	IF NOT(iActive) THEN // Clear Your Outputs Here when disabled
    	Step               := 0;
    	Complete           := False;
    	WriteUnitParams    := False;
    	WriteToEEPROM      := False;
    	ErrorID            := UINT#0;
    END_IF;

END_IF;
  
(*********************************************************************************************************************************************)
(**************************************************          Functions         ***************************************************************)
(*********************************************************************************************************************************************)

Y_EC_COE_SdoWritePosNumerator(Record := Numerator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2701, Subindex := BYTE#1, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WritePosNum_Done, 
    Busy        => WritePosNum_Busy, 
    Error       => WritePosNum_Error, 
    ErrorID     => WritePosNum_ErrorID);

Y_EC_COE_SdoWritePosDenominator(Record := Denominator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2701, Subindex := BYTE#2, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WritePosDenom_Done, 
    Busy        => WritePosDenom_Busy, 
    Error       => WritePosDenom_Error, 
    ErrorID     => WritePosDenom_ErrorID);

Y_EC_COE_SdoWriteVelNumerator(Record := SpeedNumerator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2702, Subindex := BYTE#1, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteVelNum_Done, 
    Busy        => WriteVelNum_Busy, 
    Error       => WriteVelNum_Error, 
    ErrorID     => WriteVelNum_ErrorID);

Y_EC_COE_SdoWriteVelDenominator(Record := SpeedDenominator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2702, Subindex := BYTE#2, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteVelDenom_Done, 
    Busy        => WriteVelDenom_Busy, 
    Error       => WriteVelDenom_Error, 
    ErrorID     => WriteVelDenom_ErrorID);

Y_EC_COE_SdoWriteAccelNumerator(Record := AccelNumerator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2703, Subindex := BYTE#1, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteAccelNum_Done, 
    Busy        => WriteAccelNum_Busy, 
    Error       => WriteAccelNum_Error, 
    ErrorID     => WriteAccelNum_ErrorID);


Y_EC_COE_SdoWriteAccelDenominator(Record := AccelDenominator, Execute := WriteUnitParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#2703, Subindex := BYTE#2, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteAccelDenom_Done, 
    Busy        => WriteAccelDenom_Busy, 
    Error       => WriteAccelDenom_Error, 
    ErrorID     => WriteAccelDenom_ErrorID);

Y_EC_COE_SdoWriteEEPROM(Record := EEPROMValue, Execute := WriteToEEPROM, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := WORD#16#1010, Subindex := BYTE#1, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False,
    Done        => WriteEEPROM_Done, 
    Busy        => WriteEEPROM_Busy, 
    Error       => WriteEEPROM_Error, 
    ErrorID     => WriteEEPROM_ErrorID);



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
    IF PrmValueOutOfRange   THEN ErrorID := UINT#106; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF PrmRatioOutOfRange   THEN ErrorID := UINT#107; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    IF WriteError           THEN ErrorID := UINT#108; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    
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