/*********************************************************************************** 
*                       CiA402_SetPosition
*
*   This function block sets the Current Position of the CiA-402 axis to the Desired value 
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)

R_TRIG_Exe(CLK := Execute);

// This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)
//  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.
IF NOT(Execute) AND NOT(iActive) AND NOT(Busy) AND NOT(Done) AND NOT(Error) THEN RETURN; END_IF;

iActive:= Execute OR (iActive AND NOT(Done) AND NOT(Error));


(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

//Things to do when the function block starts up for the first time

IF R_TRIG_Exe.Q THEN
    Step                := 10;
    BusError            := False;
    DeviceError         := False;
    StateError          := False;
    ModeError           := False;
    MotionError         := False;
    InputError          := False;
    WriteError          := False;
    ErrorDuringHoming   := False;
    StationAddress      := CiA402_Axis.AxisInfo_CiA402.StationAddress; 
    NetworkAddress      := WORD#16#1;
    Scaler              := CiA402_Axis.AxisInfo.DriveConversion.posScale;
    

    //---------- State Check -------------
    //---------------------------------------------------
    // NA - Position can be set in any state provided the axis is not moving
    /*
    IF ... THEN
        StateError  := True;
    
    END_IF;
    */
       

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
    // SetPosition is only allowed when in a Position-type mode
    CurrentMode := CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur;
    IF  (CurrentMode <> 0) AND
        (CurrentMode <> 1) AND
        (CurrentMode <> 6) AND
        (CurrentMode <> 7) AND
        (CurrentMode <> 8) OR
        CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq THEN // A Mode change is already in progress
        
        ModeError := True;
   
    END_IF;


    //---------- Motion Check -------------
    //---------------------------------------------------
    // Some functions require that the motion is stopped
    
    // Cannot set a new position while the axis is moving by some other command
    // Homing FBs cannot interrupt other Homing FBs already in progress. 
    IF CiA402_Axis.AxisInfo_CiA402.FBSts.MotionActive OR
        CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive OR
        CiA402_Axis.AxisInfo_CiA402.FBSts.StoppingActive THEN
        MotionError     := True;
    
    END_IF;


    //---------- Input Validation -------------
    //---------------------------------------------------
    // Ensure that all inputs are in the proper range
    
    IF ((Position * Scaler) > LREAL#536870911.0) OR
        ((Position * Scaler) < LREAL#-536870912.0) THEN
        InputError := True;
    END_IF;
     
 
  
END_IF;

BusError    := NOT(CiA402_Axis.AxisInfo_CiA402.CommsOK) OR BusError; //Latch in until block execution is toggled
DeviceError := CiA402_Axis.AxisInfo_CiA402.StatusWord.Fault OR DeviceError; //Latch in until block execution is toggled

Error := (Execute OR iActive) AND(BusError OR DeviceError OR StateError OR ModeError OR MotionError OR InputError);

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************) 
      
// Set Position   
IF iActive AND NOT(Error) THEN
    CASE Step OF
        
        10: //Set Homing Parameters
            // Home Methods
            /***************************
               0 = No Homing
               1 = With the Negative Limit Switch and Index Pulse
               2 = With the Positive Limit Switch and Index Pulse
               7-10 With Home Switch and Index Pulse starting Positive
                 7  = Negative Edge, Finish in Neg Direction
                 8  = Negative Edge, Finish in Pos Direction
                 9  = Positive Edge, Finish in Neg Direction
                 10 = Positive Edge, Finish in Pos Direction
               11-14 With Home Switch and Index Pulse starting Negative
                 11 = Positive Edge, Finish in Pos Direction
                 12 = Positive Edge, Finish in Neg Direction
                 13 = Negative Edge, Finish in Pos Direction
                 14 = Negative Edge, Finish in Neg Direction
               24 = With Home Switch starting Positive
               28 = With Home Switch starting Negative
               33 = With Index Pulse starting Negative
               34 = With Index Pulse starting Positive
               35, 37 = With Current Position. 35 is considered Obsolete. 37 is the Default Method
            */

            CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive  := True;

            HomeMethod          := SINT#37; // Homing with the Current Position
            HomeMethodIndex     := WORD#16#6098;
            
            //Calculate the new Absolute Encoder Offset
            HomeOffset          := TO_DINT(Position * Scaler); // Current Position [User Reference Units]
            HomeOffsetIndex     := WORD#16#607C;
                    
            /* Parameters for other homing methods that require motion
            HomeSpeed1          := UDINT#0;
            HomeSpeed2          := UDINT#0;
            HomeSpeedIndex      := WORD#16#6099;
            
            HomeAccel           := UDINT#0;
            HomeAccelIndex      := WORD#16#609A;
            */
            WriteHomingParams   := True;
            
            If WriteHomeMethod_Done AND WriteHomeOffset_Done THEN
                WriteHomingParams   := False;
                Step := 20;
 
            End_if;
            
            If WriteHomeMethod_Error THEN
                WriteError          := True;
                ErrorID             := WriteHomeMethod_ErrorID;
                Step := 999;

             End_if;
            
            If WriteHomeOffset_Error THEN
                WriteError          := True;
                ErrorID             := WriteHomeOffset_ErrorID;
                Step := 999;

             End_if;

          
        20: //Execute the Homing Function

           // Set Op-specific bits for Homing
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4 := True;   //Bit4: Homing Start: 1=start or cont. homing, 0 = do not start homing
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b5 := FALSE;  //Bit5: Reserved
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b6 := FALSE;  //Bit6: Reserved
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b8 := FALSE;  //Bit8: Halt: 0 = enables Bit4, 1 = Stop by Halt Option Code (605Dh)
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b9 := FALSE;  //Bit9: Reserved
            
            // Set Mode
            CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Req := CiA402_OPmode#Homing;                    
            CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq := True;
                              
            //Wait for Mode change
            IF CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur = CiA402_OPmode#Homing THEN 
                Step := 30;                    

            END_IF;                    
            
        30: //Complete the mode change request. Wait for Homing completion
            CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq     := False;
            
            // Homing Status Bits
            /***************************
               Error   Status   Target Reached
               Bit13    Bit12   Bit10
               0        0       0       Homing is in Progress (searching for home position)
               0        0       1       Homing was interrupted or not yet started (Ready to start Homing)
               0        1       0       Home Position is Discovered/Defined but the operation is still In Progress
               0        1       1       Homing Completed Normally
               1        0       0       Homing Error, still moving
               1        0       1       Homing Error, stopped
            */
            
            If  CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b10
                  (* AND CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b12 *) /* For Yaskawa Sigma-X ver.0x200008
                                                                                    Bit12 does not operate when motor is de-energized.
                                                                                    Ignore for HomeToCurrentPos method until corrected.  */ 
                  AND NOT(CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b13) THEN // Completed Normally
                Step := 40;
                
            ELSIF CiA402_Axis.AxisInfo_CiA402.StatusWord.OpModeSts_b13 OR 
                   (CiA402_Axis.AxisInfo_CiA402.ModeOfOperation_Cur <> CiA402_OPmode#Homing) THEN // Error During Homing
                ErrorDuringHoming   := True;
                WriteHomingParams   := False;
                CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := False;
                CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq         := False;
                CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive          := False;
                Step := 999;    
                               
            End_if;
 
 
        40: //Homing Done
            Complete := True;
            CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := False;
            CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq         := False;
            CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive          := False;

    END_CASE;
    
ELSE
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4    := False;
    CiA402_Axis.AxisInfo_CiA402.FBCmd.ModeChangeReq         := False;
    CiA402_Axis.AxisInfo_CiA402.FBSts.HomingActive          := False;
	IF NOT(iActive) THEN // Clear Your Outputs Here when disabled
    	Step               := 0;
    	Complete           := False;
    	WriteHomingParams  := False;
    	ErrorID            := UINT#0;
    END_IF;

END_IF;

(*********************************************************************************************************************************************)
(**************************************************          Functions         ***************************************************************)
(*********************************************************************************************************************************************)

Y_EC_COE_SdoWriteHomeOffset(Record := HomeOffset, Execute := WriteHomingParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := HomeOffsetIndex, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteHomeOffset_Done, 
    Busy        => WriteHomeOffset_Busy, 
    Error       => WriteHomeOffset_Error, 
    ErrorID     => WriteHomeOffset_ErrorID);

Y_EC_COE_SdoWriteHomeMethod(Record := HomeMethod, Execute := WriteHomingParams, NetworkID := NetworkAddress, StationAddress := StationAddress, Index := HomeMethodIndex, Subindex := BYTE#0, Length := UDINT#0, Timeout := UINT#0, CompleteAccess := False, 
    Done        => WriteHomeMethod_Done, 
    Busy        => WriteHomeMethod_Busy, 
    Error       => WriteHomeMethod_Error, 
    ErrorID     => WriteHomeMethod_ErrorID);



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
    IF ErrorDuringHoming    THEN ErrorID := UINT#106; END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
    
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