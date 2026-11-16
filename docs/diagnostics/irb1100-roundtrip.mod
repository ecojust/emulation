MODULE KINCHK
  ! Diagnostic for ABB IRB 1100-4/0.58; no motion instructions.
  ! Uses the original P007 and Emulation J_P007 provided in the report.
  ! Keep tool0, wobj0, ProgDisp and EOffs unchanged between calculations.
  CONST robtarget DiagInput := [[399.047,104.44,450.658],[0.5,0,0.866025404,0],[0,-1,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
  CONST jointtarget DiagEmuJoints := [[16.906127,16.777565,7.127164,-64.273431,16.233631,71.99145],[9E9,9E9,9E9,9E9,9E9,9E9]];
  VAR jointtarget DiagCalcJoints;
  VAR robtarget DiagBack;
  VAR robtarget DiagEmuPose;
  LOCAL VAR iodev DiagFile;

  ! Convert each scalar to dnum before formatting to retain its stored precision.
  ! One field per line avoids the RAPID 80-character string limit.
  LOCAL PROC WriteDiagNum(string fieldName, num value)
    Write DiagFile, fieldName + "=" + ValToStr(NumToDnum(value));
  ENDPROC

  LOCAL PROC WriteDiagExternal(string prefix, extjoint value)
    WriteDiagNum prefix + ".eax_a", value.eax_a;
    WriteDiagNum prefix + ".eax_b", value.eax_b;
    WriteDiagNum prefix + ".eax_c", value.eax_c;
    WriteDiagNum prefix + ".eax_d", value.eax_d;
    WriteDiagNum prefix + ".eax_e", value.eax_e;
    WriteDiagNum prefix + ".eax_f", value.eax_f;
  ENDPROC

  LOCAL PROC WriteDiagJoints(string prefix, jointtarget value)
    WriteDiagNum prefix + ".robax.rax_1", value.robax.rax_1;
    WriteDiagNum prefix + ".robax.rax_2", value.robax.rax_2;
    WriteDiagNum prefix + ".robax.rax_3", value.robax.rax_3;
    WriteDiagNum prefix + ".robax.rax_4", value.robax.rax_4;
    WriteDiagNum prefix + ".robax.rax_5", value.robax.rax_5;
    WriteDiagNum prefix + ".robax.rax_6", value.robax.rax_6;
    WriteDiagExternal prefix + ".extax", value.extax;
  ENDPROC

  LOCAL PROC WriteDiagTarget(string prefix, robtarget value)
    WriteDiagNum prefix + ".trans.x", value.trans.x;
    WriteDiagNum prefix + ".trans.y", value.trans.y;
    WriteDiagNum prefix + ".trans.z", value.trans.z;
    WriteDiagNum prefix + ".rot.q1", value.rot.q1;
    WriteDiagNum prefix + ".rot.q2", value.rot.q2;
    WriteDiagNum prefix + ".rot.q3", value.rot.q3;
    WriteDiagNum prefix + ".rot.q4", value.rot.q4;
    WriteDiagNum prefix + ".robconf.cf1", value.robconf.cf1;
    WriteDiagNum prefix + ".robconf.cf4", value.robconf.cf4;
    WriteDiagNum prefix + ".robconf.cf6", value.robconf.cf6;
    WriteDiagNum prefix + ".robconf.cfx", value.robconf.cfx;
    WriteDiagExternal prefix + ".extax", value.extax;
  ENDPROC

  PROC CheckRoundTrip()
    Close DiagFile;
    Open "HOME:"\File:="irb1100-roundtrip.txt", DiagFile\Write;
    Write DiagFile, "format=emulation-irb1100-roundtrip-v1";
    Write DiagFile, "model=ABB IRB 1100-4/0.58";
    Write DiagFile, "tool=tool0; wobj=wobj0";
    Write DiagFile, "units=mm,deg; quaternion=w,x,y,z";
    Write DiagFile, "status=started";
    WriteDiagTarget "DiagInput", DiagInput;
    WriteDiagJoints "DiagEmuJoints", DiagEmuJoints;
    DiagCalcJoints := CalcJointT(DiagInput, tool0\WObj:=wobj0);
    DiagBack := CalcRobT(DiagCalcJoints, tool0\WObj:=wobj0);
    DiagEmuPose := CalcRobT(DiagEmuJoints, tool0\WObj:=wobj0);
    WriteDiagJoints "DiagCalcJoints", DiagCalcJoints;
    WriteDiagTarget "DiagBack", DiagBack;
    WriteDiagTarget "DiagEmuPose", DiagEmuPose;
    Write DiagFile, "status=complete";
    Close DiagFile;
    TPWrite "Saved: HOME:/irb1100-roundtrip.txt";
  ERROR
    Close DiagFile;
    RAISE;
  ENDPROC
ENDMODULE
