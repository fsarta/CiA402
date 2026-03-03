/*********************************************************************************** 
*                       CiA402_Driver
*
*   This function block is the Interface Driver for a connection to a CiA-402 axis over EtherCAT
*
*   There must be 1 and only 1 CiA402_Driver function block in the program for each device to manage the
*       communications through the PDO Mappings.
*
*   It performs several functions:
*       - Checks the communication to the device on the network. If the device is in Op_State then
            the rest of the communications for read/write are enabled
        - Reads the status of the device from the PDO map Status Word and retrieves the current Mode
        - Analyzes the Status Word to determine the current State
        - Provides mode and state information to the rest of the application code
        - Writes commands and other data into the Control Word and Registers.
*
*
************************************************************************************/


(*********************************************************************************************************************************************)
(*****************************************************           Events Section         ******************************************************)
(*********************************************************************************************************************************************)
(*  Never put R_TRIG / F_TRIG functions under conditional logic such as IF statements  *)
R_TRIG_Enable(CLK:=Enable);    			(*  For capturing the rising edge of Enable  *)

(*  This line causes the function block to exit if the execute, and all outputs are off.  (For efficiency.)  *)
(*  IMPORTANT, be sure to include CommandAborted in the interlock logic if a motion block will be used.      *)
IF NOT(Enable) AND NOT(iActive) THEN RETURN; END_IF;

iActive:= Enable OR Valid;  	(*  This keeps the function executing while enable held on or an internal state is still busy  *)

(*********************************************************************************************************************************************)
(**************************************************          Initialization Section         **************************************************)
(*********************************************************************************************************************************************)
IF R_TRIG_Enable.Q THEN   				(*  Things to do when the function starts up for the first time  *)
    (* Initialize CiA402 strucure on function block startup to verify what the user is supplying *)
    CiA402_Axis.AxisInfo_CiA402.ControlWord.SwitchOn                := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.EnableVoltage           := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.QuickStop               := FALSE; // True = Disable QuickStop function. 
                                                                                /* in many cases, QuickStop will be redundant
                                                                                to an SS1-type sequence in the controller:
                                                                                - 1) Recognize E-stop type event
                                                                                - 2) Command a quick stop immediately
                                                                                - 3) Disable the device
                                                                                - 4)External Safety Circuit kicks in to move the
                                                                                    product to the Switch On Disabled state. */
    CiA402_Axis.AxisInfo_CiA402.ControlWord.EnableOperation         := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b4            := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b5            := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b6            := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.FaultReset              := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b8            := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.OpModeCmd_b9            := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific1   := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific2   := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific3   := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific4   := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific5   := FALSE;
    CiA402_Axis.AxisInfo_CiA402.ControlWord.ManufacturerSpecific6   := FALSE;

    StationAddressError     := CiA402_Axis.AxisInfo_CiA402.StationAddress = WORD#0; // Station Address cannot be zero
    PosScaleError           := CiA402_Axis.AxisInfo.DriveConversion.posScale = 0.0; // PosScale cannot be zero

    // Obtain the subdevice ID for later use with Diagnostics
    If NOT (StationAddressError OR PosScaleError) THEN
        AddressToId_Execute := TRUE;
    End_if;

END_IF;


(*********************************************************************************************************************************************)
(**************************************************          Main Operation Section         **************************************************)
(*********************************************************************************************************************************************)

Error := Enable AND (Error OR StationAddressError OR PosScaleError OR AddToIdFBError);

IF Enable AND NOT(Error) Then
    If (iSlaveID > UDINT#0) Then
        // Check EtherCAT communication
        CiA402_Axis.AxisInfo_CiA402.CommsOK := EC_MASTER_STATE=16#08 & EC_SLAVE_STATE[iSlaveID]=16#08;
        EC_State           := EC_SLAVE_STATE[iSlaveID];
        CASE TO_INT(EC_State) OF
             0: EC_StateDesc := 'Not Connected';
             1: EC_StateDesc := 'Init';
             2: EC_StateDesc := 'Pre-Op';
             3: EC_StateDesc := 'Bootstrap';
             4: EC_StateDesc := 'Safe-Op';
             8: EC_StateDesc := 'Op';
        
        END_CASE;
        
        EnableStatusWord   := CiA402_Axis.AxisInfo_CiA402.CommsOK;
        EnableControlWord  := CiA402_Axis.AxisInfo_CiA402.CommsOK;
        
    End_if;

ELSE
	AddressToId_Execute                     := FALSE;
	CiA402_Axis.AxisInfo_CiA402.CommsOK     := FALSE;
    EnableStatusWord                        := FALSE;
    EnableControlWord                       := FALSE;
    EC_State                                := WORD#0;
    EC_StateDesc                            := 'Unknown';
    
END_IF;


(*********************************************************************************************************************************************)
(**************************************************               Functions                 **************************************************)
(*********************************************************************************************************************************************)

Y_EC_AddressToId1(Execute := AddressToId_Execute, StationAddress := CiA402_Axis.AxisInfo_CiA402.StationAddress, 
    Error   => AddToIdFBError, 
    ErrorID => AddToIdErrorID, 
    SlaveId => iSlaveID);

    CommsOK :=  CiA402_Axis.AxisInfo_CiA402.CommsOK;


(*********************************************************************************************************************************************)
(**************************************************          Error Handling Section         **************************************************)
(*********************************************************************************************************************************************)
IF Error THEN
	IF BusError                THEN ErrorID:=UINT#4414;    END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
	IF StationAddressError     THEN ErrorID:=UINT#101;     END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
	IF PosScaleError           THEN ErrorID:=UINT#102;     END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"	
	IF AddToIdFBError          THEN ErrorID:=UINT#103;     END_IF; //Replace ErrorID with new ErrorID "Consult Device Documentation"
ELSE
	ErrorID:=UINT#0; 
END_IF;

(*********************************************************************************************************************************************)
(*****************************************************          Set Valid Output         *****************************************************)
(*********************************************************************************************************************************************)
Valid := Enable AND NOT(Error);