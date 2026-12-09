--  ===========================================================================
--  TCAS II - Traffic Alert and Collision Avoidance System
--  ===========================================================================
--  File        : src/ada/display/tcas-display.adb
--  Module      : Display and audio formatter (body)
--  Language    : Ada 2012 / SPARK 2014
--  Assurance   : DO-178C Software Level B (target)
--  Partition   : P4 DISPLAY_AUDIO
--  Requirements: REQ-002, REQ-003 (placeholder IDs)
--
--  STATUS
--    Written from tcas-display.ads ONLY. The first body of this package was
--    never committed to the repository and is lost; this one replaces it.
--    It has not been compiled, proved or tested when this header was
--    written. Everything below follows the order of decisions, the mode
--    table and the postconditions of the specification.
--
--  PURPOSE
--    Implements the four subprograms of Tcas.Display: Mode_Of, Audio_Of,
--    Init and Format. The specification holds the contracts and the reasons.
--    This body holds the decisions, written as flat chains of comparisons.
--
--  HOW THE BODY MEETS THE POSTCONDITIONS
--    Mode_Of    an advisory gives TA and RA mode first (rule R3), then the
--               level: 3 or more TA and RA, 2 TA only, 1 standby
--    Audio_Of   one if / elsif chain in the order of the specification:
--               Cleared, Reversed (Climb, Descend), Issued (Climb, Descend),
--               then the traffic phrase, then silence. The traffic phrase
--               needs three things at once: an intruder is shown, it is a
--               traffic advisory now, and the class of the previous cycle
--               was below a traffic advisory. It is allowed only for the
--               events that hold or do not start an advisory (No_Event,
--               Maintained, Clearing), which is what the postcondition
--               "a held advisory is not announced again" asks for.
--    Init       the remembered class is Other_Traffic
--    Format     builds every field in a local, then assigns the whole frame
--               at once, so no path leaves a half-written frame:
--                 advisory and rate  from the advisory of the cycle
--                 intruder fields    from the selected track, or all zero
--                 audio              from Audio_Of
--                 mode               from Mode_Of
--               and remembers the class that was shown.
--
--  DESIGN RULES (those of the specification, restated for the body)
--    R2  The frame passes Display_Port.Is_Well_Formed on every path: every
--        field has a value inside its limit, and the "no intruder" frame is
--        all zero.
--    R5  Fail closed. Without a selected track the intruder fields are 0
--        and the class is Other_Traffic.
--    R6  No loop. R7: no number but the codes of the port and the types.
--
--  WHAT THE PROOFS NEED (for the reader of the GNATprove report)
--    * Table (Output.Selected) is in range because Output_Ok gives
--      Selected <= Max_Tracks and Shown gives Selected /= 0.
--    * The relative altitude is a difference of two Altitude_Diff_Ft values,
--      each between -1 200 and 126 700, so it lies inside +-127 900.
--    * The rate is +-RA_Target_Rate_Fpm (Advisory_Ok), so its sign agrees
--      with the advisory and it fits 16 bits.
--    * Audio_Of's precondition follows from Output_Ok: Advisory_Ok, and the
--      event agrees with the advisory.
--
--  SPARK NOTES
--    * SPARK_Mode is On. No deviations are requested by this body.

pragma SPARK_Mode (On);

package body Tcas.Display is

   --  Class code of the port for a threat class (rule R7).
   function Class_Code (C : Threat_Class) return Dp.U8 is
     (case C is
        when Other_Traffic       => Dp.Class_Other,
        when Proximate_Traffic   => Dp.Class_Proximate,
        when Traffic_Advisory    => Dp.Class_Traffic,
                when Resolution_Advisory => Dp.Class_Resolution)
   with Global => null;

   --  Mode_Of

   function Mode_Of
     (Level : Sensitivity_Level;
      Adv   : Rg.Advisory) return Dp.U8
   is
      Result : Dp.U8;
   begin
      if Adv.Kind /= Rg.No_Advisory then
         Result := Dp.Mode_TA_RA;
      elsif Level >= 3 then
         Result := Dp.Mode_TA_RA;
      elsif Level = 2 then
         Result := Dp.Mode_TA_Only;
      else
         Result := Dp.Mode_Standby;
      end if;

      return Result;
   end Mode_Of;

   --  Audio_Of

   function Audio_Of
     (Event      : Rs.RA_Event;
      Adv        : Rg.Advisory;
      Shown      : Boolean;
      Class      : Threat_Class;
      Prev_Class : Threat_Class) return Dp.U8
   is
      --  the onset of a traffic advisory: shown now, not shown as one in
      --  the previous cycle, and no RA event of its own
      Traffic_Onset : constant Boolean :=
        Shown
        and then Class = Traffic_Advisory
        and then Prev_Class < Traffic_Advisory
        and then Event in Rs.No_Event | Rs.Maintained | Rs.Clearing;

      Result : Dp.U8;
   begin
      if Event = Rs.Cleared then
         Result := Dp.Audio_Clear_Of_Conflict;
      elsif Event = Rs.Reversed and then Adv.Kind = Rg.Climb then
         Result := Dp.Audio_Climb_Now;
      elsif Event = Rs.Reversed and then Adv.Kind = Rg.Descend then
         Result := Dp.Audio_Descend_Now;
      elsif Event = Rs.Issued and then Adv.Kind = Rg.Climb then
         Result := Dp.Audio_Climb;
      elsif Event = Rs.Issued and then Adv.Kind = Rg.Descend then
         Result := Dp.Audio_Descend;
      elsif Traffic_Onset then
         Result := Dp.Audio_Traffic;
      else
         Result := Dp.Audio_None;
      end if;

      return Result;
   end Audio_Of;

   --  Init

   procedure Init (S : out Formatter_State) is
   begin
      S := (Prev_Class => Other_Traffic);
   end Init;

   --  Format

   procedure Format
     (S      : in out Formatter_State;
      Own    : Sc.Ownship_Data;
      Table  : Tr.Track_Table;
      Output : Sc.Cycle_Output;
      Frame  : out Dp.Display_Frame)
   is
      Shown    : constant Boolean := Output.Selected /= Tr.No_Track;

      Slant    : Dp.U32 := 0;
      Rel_Alt  : Dp.I32 := 0;
      Bearing  : Dp.U16 := 0;
      Valid    : Dp.U8  := 0;
      Class    : Threat_Class := Other_Traffic;
      Adv_Code : Dp.U8  := Dp.Advisory_None;
      Rate     : Dp.I16 := 0;
      Audio    : Dp.U8;
   begin
      --  the advisory of the cycle: its code and its rate (rule R3)
      if Output.Adv.Kind = Rg.Climb then
         Adv_Code := Dp.Advisory_Climb;
         Rate     := Dp.I16 (Output.Adv.Target_Rate);
      elsif Output.Adv.Kind = Rg.Descend then
         Adv_Code := Dp.Advisory_Descend;
         Rate     := Dp.I16 (Output.Adv.Target_Rate);
      end if;

      --  the selected intruder, if any (rule R5)
      if Shown then
         declare
            T : constant Tr.Track := Table (Output.Selected);
         begin
            Slant   := Dp.U32 (T.Slant);
            Bearing := Dp.U16 (T.Bearing);
            Rel_Alt :=
              Dp.I32
                (Altitude_Diff_Ft (T.Altitude)
                 - Altitude_Diff_Ft (Own.Pressure.Value));
            Valid   := 1;
            Class   := Output.Selected_Class;
         end;
      end if;

      Audio :=
        Audio_Of
          (Event      => Output.Event,
           Adv        => Output.Adv,
           Shown      => Shown,
           Class      => Class,
           Prev_Class => S.Prev_Class);

      Frame :=
        (Slant_Ft        => Slant,
         Rel_Alt_Ft      => Rel_Alt,
         Bearing_Cdeg    => Bearing,
         Target_Rate_Fpm => Rate,
         Mode            => Mode_Of (Output.Level, Output.Adv),
         Advisory        => Adv_Code,
         Audio           => Audio,
         Intruder_Class  => Class_Code (Class),
         Intruder_Valid  => Valid,
         Reserved8       => 0,
         Reserved16      => 0);

      S.Prev_Class := Class;
   end Format;

end Tcas.Display;