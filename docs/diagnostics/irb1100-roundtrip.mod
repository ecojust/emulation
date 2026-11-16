MODULE KINCHK
  ! Diagnostic for ABB IRB 1100-4/0.58; no motion instructions.
  ! Uses the original P007 and Emulation J_P007 provided in the report.
  ! Keep tool0, wobj0, ProgDisp and EOffs unchanged between calculations.
  CONST robtarget DiagInput := [[399.047,104.44,450.658],[0.5,0,0.866025404,0],[0,-1,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST jointtarget DiagEmuJoints := [[16.906127,16.777565,7.127164,-64.273431,16.233631,71.99145],[9E9,9E9,9E9,9E9,9E9,9E9]];
  VAR jointtarget DiagCalcJoints;
  VAR robtarget DiagBack;
  VAR robtarget DiagEmuPose;

  PROC CheckRoundTrip()
    DiagCalcJoints := CalcJointT(DiagInput, tool0\WObj:=wobj0);
    DiagBack := CalcRobT(DiagCalcJoints, tool0\WObj:=wobj0);
    DiagEmuPose := CalcRobT(DiagEmuJoints, tool0\WObj:=wobj0);
  ENDPROC
ENDMODULE
