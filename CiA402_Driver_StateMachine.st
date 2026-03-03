/*********************************************************************************** 
*   A State Machine for basic control of a CiA-402 CANopen over EtherCAT (CoE) Axis
*
*   See section 14.1 of the Sigma-XS EtherCAT Manual for the control diagram for this example.
*
*   The user may need to modify this code to match the supported states of the device. 
*
************************************************************************************/


(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)

If R_TRIG_Enable.Q THEN
    StateDesc   := 'Not Ready to Switch On';
    TempAxisState   := CiA402_StateModel#NotReady;

    //--------- Create State Variables ---------
    //---------------------------------------------------
    // Define masks for each State. These masks are applied to the StatusWord.
    // 1 = Look at this bit when checking for a particular state
    // 0 = Ignore this bit when checking for a particular state
    // Consult the User Manual for the product to confirm which status bits are relevant 
    NotReadyMask    := 2#100_1111;
    DisabledMask    := 2#100_1111;
    ReadyMask       := 2#110_1111;
    SwitchedOnMask  := 2#10_0111_1111;
    EnabledMask     := 2#10_0111_1111;
    QuickStopMask   := 2#110_1111;
    FaultMask       := 2#100_1111;
    
    // Define the result of (StatusWord AND Mask) that means the device is in a particular state.
    NotReadyState   := 16#0;
    DisabledState   := 2#100_0000;
    ReadyState      := 2#010_0001;
    SwitchedOnState := 2#10_0011_0011;
    EnabledState    := 2#10_0011_0111;
    QuickStopState  := 2#000_0111;
    FaultState      := 2#000_1000;
    
    //Define the Commands (transitions) that will move to the next State
    ShutdownCmd        := to_word(2#0000_0110);
    SwitchOnCmd        := to_word(2#0000_0111);
    EnableOpCmd        := to_word(2#0000_1111);
    FaultResetCmd      := to_word(2#1000_0000);       

END_IF;

/*
NotReady                    := 0, // Not Ready to Switch On
Disabled                    := 1, // Switch on Disabled
Ready                       := 2, // Ready to Switch On
SwitchedOn                  := 3, // Switched On
Enabled                     := 4, // Operation Enabled
QuickStop                   := 5, // Quick Stop Active
FaultReaction               := 6, // Fault Reaction Active
Faulted                     := 7  // Fault
*/

(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)
If Enable AND CommsOK Then

    //--------- Get the Axis Status Information ---------
    //---------------------------------------------------


    // Apply Manufacturer-Specific Status from the Status Word
    HBB := CiA402_Axis.AxisInfo_CiA402.StatusWord.ManufacturerSpecific3; // True => in HBB (STO) No motion is possible
    
    //Waterfall Technique for Status Description
    TempStateDesc := 'Unknown';
    TempAxisState := 0;
    
    //Check for Disabled State
    DisabledMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND DisabledMask);
    If DisabledMaskResult = DisabledState Then
        TempStateDesc   := 'Switch on Disabled';
        TempAxisState   := CiA402_StateModel#Disabled;
    End_if;
    
    //Check for Ready to Switch On State
    ReadyMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND ReadyMask);
    If ReadyMaskResult = ReadyState Then
        TempStateDesc   := 'Ready to Switch On';
        TempAxisState   := CiA402_StateModel#Ready;
    End_if;
  
    //Check for Switched On State
    SwitchedOnMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND SwitchedOnMask);
    If SwitchedOnMaskResult = SwitchedOnState Then
        TempStateDesc   := 'Switched On';
        TempAxisState   := CiA402_StateModel#SwitchedOn;
    End_if;

    //Check for Operation Enabled State
    EnabledMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND EnabledMask);
    If EnabledMaskResult = EnabledState Then
        TempStateDesc   := 'Operation Enabled';
        TempAxisState   := CiA402_StateModel#Enabled;
    End_if;
    
    //Check for Quick Stop Active State
    QuickStopMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND QuickStopMask);
    If QuickStopMaskResult = QuickStopState Then
        TempStateDesc   := 'Quick Stop Active';
        TempAxisState   := CiA402_StateModel#QuickStop;
    End_if;

    //Check for Fault State
    FaultMaskResult :=  (CiA402_PDO_DataStruct.StatusData.StatusWord AND FaultMask);
    If FaultMaskResult = FaultState Then
        TempStateDesc   := 'Fault';
        TempAxisState   := CiA402_StateModel#Faulted;
    End_if;

    //Bottom of waterfall
    StateDesc       := TempStateDesc;
    AxisState       := TempAxisState;
    PON             := CiA402_PDO_DataStruct.StatusData.StatusWord.x4;  // Voltage Enabled
    SVON            := CiA402_PDO_DataStruct.StatusData.StatusWord.x2;  // Operation Enabled
    ServoWarning    := CiA402_PDO_DataStruct.StatusData.StatusWord.x7;  // Warning
    ServoError      := CiA402_PDO_DataStruct.StatusData.StatusWord.x3;  // Fault
    Ready           := PON AND CiA402_PDO_DataStruct.StatusData.StatusWord.x0 AND Not(HBB);
    CiA402_Axis.AxisInfo_CiA402.State := AxisState; // Move the current state into the AxisRef so it can be used by other FBs. 
    

    //---------- Set the Axis Control Information -------------
    //---------------------------------------------------
    TempCmdWord := CiA402_PDO_DataStruct.ControlData.ControlWord; // Load the current value of the Control Word
    
    Case AxisState OF
        CiA402_StateModel#Disabled :// AxisState=0
            If Not(HBB) OR Shutdown THEN
                TempCmdWord := ShutdownCmd; // Shutdown
            End_if;

       CiA402_StateModel#Ready :// AxisState=2
            If (PON AND NOT(HBB)) OR SwitchOn THEN
                TempCmdWord := SwitchOnCmd; // Switch On
            End_if;

       CiA402_StateModel#SwitchedOn :// AxisState=3
            If CiA402_Axis.AxisInfo_CiA402.FBCmd.ServoOn THEN
                TempCmdWord := EnableOpCmd; // Enable Operation
            ELSIF Shutdown THEN
                TempCmdWord := ShutdownCmd; // Shutdown
            End_if;
  
       CiA402_StateModel#Enabled :// AxisState=4
            If Not(CiA402_Axis.AxisInfo_CiA402.FBCmd.ServoOn) THEN
                TempCmdWord.x3 := False; /* Disable Operation. Only control this bit. While enabled, other bits
                                            of the control word will be used for motion. */
            ELSIF Shutdown THEN
                TempCmdWord := ShutdownCmd; // Shutdown
            End_if;

       CiA402_StateModel#Faulted :// AxisState=7
            If FaultReset THEN
                TempCmdWord := FaultResetCmd; // Fault Reset
            End_if;

    End_Case;
    
    /* Force to Disabled State if HBB is active. The state model will not automatically branch. */
    If (HBB OR MyQuickStop) then TempCmdWord := to_word(2#0000_0010); End_if; // QuickStop

    //Bottom of Waterfall
    // Set the overall state command bits.
    CiA402_Axis.AxisInfo_CiA402.ControlWord.SwitchOn                := TempCmdWord.x0;  
    CiA402_Axis.AxisInfo_CiA402.ControlWord.EnableVoltage           := TempCmdWord.x1;  
    CiA402_Axis.AxisInfo_CiA402.ControlWord.QuickStop               := TempCmdWord.x2;  
    CiA402_Axis.AxisInfo_CiA402.ControlWord.EnableOperation         := TempCmdWord.x3;  
    CiA402_Axis.AxisInfo_CiA402.ControlWord.FaultReset              := TempCmdWord.x7
                                                                       OR CiA402_Axis.AxisInfo_CiA402.FBCmd.AlarmReset;                     ;  
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b8            := CiA402_Axis.AxisInfo_CiA402.FBCmd.Halt;
    
ELSE
    StateDesc       := 'Not Valid';
    PON             := False;
    SVON            := False;
    Ready           := False;
    HBB             := False;
    ServoWarning    := False;
    ServoError      := False;
        
    
End_if;

(*********************************************************************************************************************************************)
(**************************************************               Functions                 **************************************************)
(*********************************************************************************************************************************************)


