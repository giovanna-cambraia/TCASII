--  ===========================================================================
--  TCAS II - Traffic Alert and Collision Avoidance System
--  ===========================================================================
--  File        : tests/unit/ada/test_display.adb
--  Module      : Unit tests of the display and audio formatter (plain Ada)
--  Language    : Ada 2012 (the tests are not in the SPARK subset)
--  Assurance   : DO-178C Software Level B (target), verification artifact
--  Tests       : src/ada/display/tcas-display.ads and .adb
--  Requirements: REQ-002, REQ-003 (placeholder IDs)
--
--  PURPOSE
--    Checks every behavior promised in tcas-display.ads: the display mode,
--    the audio phrase in the order of its decisions, the frame built for
--    each cycle, the memory of the previous class, and the two checks on
--    the inputs (Advisory_Ok, Output_Ok). GNATprove proves that Format
--    always gives a frame that passes Display_Port.Is_Well_Formed; these
--    tests check that the frame says the RIGHT thing.
--
--  DESIGN RULES OF THE TESTS
--    T1  Expected values are worked out by hand and written next to each
--        check. The sweeps use an ORACLE written in a different form from
--        the body: tables indexed by numbers and a case on the event number,
--        instead of the chain of comparisons that the body uses.
--    T2  Tests that call Audio_Of, Format and Mode_Of give only inputs that
--        keep their preconditions (valid advisories, events that agree with
--        the advisory, a selected track that is active). The refusal of bad
--        inputs is tested through Advisory_Ok and Output_Ok, which are
--        public.
--    T3  The sweeps cover EVERY combination that the preconditions allow.
--        The counts are worked out by hand (see SWEEP COUNTS) and checked,
--        so a loop that silently covers less is caught.
--    T4  The behaviors that the specification lists as KNOWN SIMPLIFICATIONS
--        are pinned by a test (the traffic phrase plays while an advisory is
--        held; it is not repeated when the selected aircraft changes; the
--        relative altitude uses the ownship altitude even if invalid). When
--        they are corrected in v2, those tests must change with them, and
--        that is intended.
--    T5  Output: one line per failed check, then a summary. The exit status
--        is 1 if anything failed, else 0, so a script can use it.
--
--  HAND-WORKED TABLES
--    Mode_Of      advisory present            2 (TA and RA), any level
--                 no advisory: level 1  0, level 2  1, levels 3 .. 7  2
--    Audio codes  0 none  1 "Traffic, traffic"  2 "Climb, climb"
--                 3 "Descend, descend"  4 "Climb, climb now"
--                 5 "Descend, descend now"  6 "Clear of conflict"
--    Events       0 No_Event  1 Issued  2 Maintained  3 Reversed
--                 4 Clearing  5 Cleared      Classes: 0 Other  1 Proximate
--                 2 Traffic advisory  3 Resolution advisory
--    Tracks used  track 1   slant 0        bearing 0       altitude  -1 200
--                 track 5   slant 12 000   bearing 9 000   altitude  10 500
--                 track 6   slant 20 000   bearing 18 000  altitude   9 000
--                 track 60  slant 150 000  bearing 35 999  altitude 126 700
--    Ownship      10 000 ft (valid), or invalid with Value 0, or the extremes
--                 -1 200 and 126 700 ft in the hand cases
--
--  SWEEP COUNTS
--    Mode_Of     7 levels x 3 advisories = 21
--    Audio_Of    (No_Event, Maintained, Clearing: 3 events x 3 advisories = 9)
--                + (Issued, Reversed: 2 events x 2 advisories = 4)
--                + (Cleared: 1) = 14 pairs x 2 shown x 4 classes x 4 previous
--                = 448 calls. Histogram of the phrases: none 270, "Traffic"
--                18 (shown, class traffic, previous below traffic: 2 of the
--                32 (shown, class, previous) cases, for 9 pairs), and each of
--                the phrases 2 .. 6 exactly 32
--    Format      levels 2 .. 7 (6) x (event, advisory) pairs that agree (10:
--                Issued, Maintained, Reversed and Clearing with Climb or
--                Descend = 8, No_Event and Cleared with no advisory = 2)
--                x 5 selections (none, tracks 1, 5, 6 and 60) x 4 classes
--                x 4 previous classes x 2 ownship states = 9 600 frames
--
--  TESTS BY GROUP
--    inputs   : Advisory_Ok, Output_Ok
--    mode     : Mode_Of by hand, sweep
--    audio    : Audio_Of by hand (every decision), sweep
--    init     : Init
--    format   : Format by hand (traffic onset, RA issued, reversal, clearing,
--               clear of conflict, no intruder, level 2 with an advisory,
--               the known simplifications, extremes), sweep
--
--  USAGE (from the project root; no project file is needed)
--    mkdir -p build/obj_test build/bin
--    gnatmake tests/unit/ada/test_display.adb -gnat2012 -gnatwa \
--        -D build/obj_test -o build/bin/test_display.exe \
--        -Isrc/ada/common -Isrc/ada/common/types \
--        -Isrc/ada/common/config -Isrc/ada/common/units \
--        -Isrc/ada/decoder -Isrc/ada/tracker -Isrc/ada/threat \
--        -Isrc/ada/ra -Isrc/ada/scheduler -Isrc/ada/display \
--        -Isrc/bindings
--    build/bin/test_display.exe
--
--  NOTES
--    * tcas2.gpr does not list tests/, so the project build never sees this
--      program (it has a main procedure and is not part of the product).
--    * If a check fails, recheck the hand arithmetic written next to it
--      before blaming the formatter.

with Ada.Command_Line;
with Ada.Text_IO;

with Tcas.Config;
with Tcas.Display;
with Tcas.Display_Port;
with Tcas.RA;
with Tcas.RA_State;
with Tcas.Scheduler;
with Tcas.Tracker;
with Tcas.Types;

procedure Test_Display is

   package Dp renames Tcas.Display_Port;
   package Ds renames Tcas.Display;
   package Rg renames Tcas.RA;
   package Rs renames Tcas.RA_State;
   package Sc renames Tcas.Scheduler;
   package Tr renames Tcas.Tracker;
   package Ty renames Tcas.Types;

   use type Dp.Display_Frame;
   use type Rs.RA_Event;
   use type Ty.Threat_Class;
   use type Ty.Altitude_Ft;
   use type Ty.Vertical_Rate_Fpm;

   --  Test bookkeeping

   Total  : Natural := 0;
   Failed : Natural := 0;

   procedure Check (Name : String; Condition : Boolean) is
   begin
      Total := Total + 1;
      if not Condition then
         Failed := Failed + 1;
         Ada.Text_IO.Put_Line ("FAIL: " & Name);
      end if;
   end Check;

   procedure Expect (Name : String; Actual, Expected : Integer) is
   begin
      Check (Name & " (expected" & Integer'Image (Expected)
             & ", got" & Integer'Image (Actual) & ")",
             Actual = Expected);
   end Expect;

   --  Inputs

   No_Adv : constant Rg.Advisory :=
     (Kind => Rg.No_Advisory, Sense => Ty.No_Sense, Target_Rate => 0);

   Climb_Adv : constant Rg.Advisory :=
     (Kind        => Rg.Climb,
      Sense       => Ty.Upward,
      Target_Rate => Tcas.Config.RA_Target_Rate_Fpm);

   Descend_Adv : constant Rg.Advisory :=
     (Kind        => Rg.Descend,
      Sense       => Ty.Downward,
      Target_Rate => -Tcas.Config.RA_Target_Rate_Fpm);

   type Adv_Array is array (0 .. 2) of Rg.Advisory;

   --  index 0 none, 1 climb, 2 descend (the advisory codes of the port)
   Advs : constant Adv_Array := (0 => No_Adv, 1 => Climb_Adv, 2 => Descend_Adv);

   function Make_Output
     (Level : Integer;
      Event : Rs.RA_Event;
      Adv   : Rg.Advisory;
      Sel   : Natural;
      Class : Ty.Threat_Class) return Sc.Cycle_Output is
     (Level          => Ty.Sensitivity_Level (Level),
      Event          => Event,
      Adv            => Adv,
      Selected       => Sel,
      Selected_Class => Class,
      Dropped        => 0,
      Rejected       => 0);

   function Own_Alt (Valid : Boolean; Alt : Integer) return Sc.Ownship_Data is
     (Pressure   => (Valid => Valid, Value => Ty.Altitude_Ft (Alt)),
      Radio      => (Valid => False, Value => 0),
      Rate_Valid => False,
      Rate       => 0);

   --  The ownship used by the sweeps: valid at 10 000 ft, or invalid.
   Own_Set : constant array (Boolean) of Sc.Ownship_Data :=
     (False => Own_Alt (False, 0),
      True  => Own_Alt (True, 10_000));

   --  Tracks 1, 5, 6 and 60 are active (see HAND-WORKED TABLES).
   function Make_Table return Tr.Track_Table is
      T : Tr.Track_Table;
   begin
      T (1) := (State => Tr.Active, Address => 1, Slant => 0,
                Range_Rate => 0, Bearing => 0, Altitude => -1_200,
                Vertical_Rate => 0, Age => 0, Updates => 2);
      T (5) := (State => Tr.Active, Address => 5, Slant => 12_000,
                Range_Rate => 0, Bearing => 9_000, Altitude => 10_500,
                Vertical_Rate => 0, Age => 0, Updates => 2);
      T (6) := (State => Tr.Active, Address => 6, Slant => 20_000,
                Range_Rate => 0, Bearing => 18_000, Altitude => 9_000,
                Vertical_Rate => 0, Age => 0, Updates => 2);
      T (60) := (State => Tr.Active, Address => 60, Slant => 150_000,
                 Range_Rate => 0, Bearing => 35_999, Altitude => 126_700,
                 Vertical_Rate => 0, Age => 0, Updates => 2);
      return T;
   end Make_Table;

   --  The oracle (rule T1): tables and a case on numbers

   Mode_Table : constant array (1 .. 7) of Integer := (0, 1, 2, 2, 2, 2, 2);
   Rate_Table : constant array (0 .. 2) of Integer := (0, 1_500, -1_500);
   Class_Codes : constant array (0 .. 3) of Integer := (0, 1, 2, 3);

   function Oracle_Audio
     (Event   : Rs.RA_Event;
      Adv_Idx : Natural;
      Shown   : Boolean;
      Class   : Ty.Threat_Class;
      Prev    : Ty.Threat_Class) return Integer
   is
      E : constant Natural := Rs.RA_Event'Pos (Event);
      C : constant Natural := Ty.Threat_Class'Pos (Class);
      P : constant Natural := Ty.Threat_Class'Pos (Prev);
   begin
      case E is
         when 5 =>
            return 6;
         when 3 =>
            return (if Adv_Idx = 1 then 4 else 5);
         when 1 =>
            return (if Adv_Idx = 1 then 2 else 3);
         when others =>
            return (if Shown and then C = 2 and then P < 2 then 1 else 0);
      end case;
   end Oracle_Audio;

   type Track_Facts is record
      Slant   : Integer;
      Bearing : Integer;
      Alt     : Integer;
   end record;

   function Facts (Sel : Natural) return Track_Facts is
     (case Sel is
        when 1      => (0, 0, -1_200),
        when 5      => (12_000, 9_000, 10_500),
        when 6      => (20_000, 18_000, 9_000),
        when 60     => (150_000, 35_999, 126_700),
        when others => (0, 0, 0));

   --  The frame that the formatter must build, from the oracle tables.
   function Expected_Frame
     (Level     : Natural;
      Adv_Idx   : Natural;
      Event     : Rs.RA_Event;
      Sel       : Natural;
      Class     : Ty.Threat_Class;
      Prev      : Ty.Threat_Class;
      Own_Valid : Boolean) return Dp.Display_Frame
   is
      Shown   : constant Boolean := Sel /= 0;
      Fact    : constant Track_Facts := Facts (Sel);
      Own_Ft  : constant Integer := (if Own_Valid then 10_000 else 0);
      Mode    : constant Integer :=
        (if Adv_Idx /= 0 then 2 else Mode_Table (Level));
      Slant   : constant Integer := (if Shown then Fact.Slant else 0);
      Bearing : constant Integer := (if Shown then Fact.Bearing else 0);
      Rel     : constant Integer :=
        (if Shown then Fact.Alt - Own_Ft else 0);
      Class_C : constant Integer :=
        (if Shown then Class_Codes (Ty.Threat_Class'Pos (Class)) else 0);
      Valid   : constant Integer := (if Shown then 1 else 0);
      Audio   : constant Integer :=
        Oracle_Audio (Event, Adv_Idx, Shown, Class, Prev);
   begin
      return
        (Slant_Ft        => Dp.U32 (Slant),
         Rel_Alt_Ft      => Dp.I32 (Rel),
         Bearing_Cdeg    => Dp.U16 (Bearing),
         Target_Rate_Fpm => Dp.I16 (Rate_Table (Adv_Idx)),
         Mode            => Dp.U8 (Mode),
         Advisory        => Dp.U8 (Adv_Idx),
         Audio           => Dp.U8 (Audio),
         Intruder_Class  => Dp.U8 (Class_C),
         Intruder_Valid  => Dp.U8 (Valid),
         Reserved8       => 0,
         Reserved16      => 0);
   end Expected_Frame;

   --  True for the (event, advisory) pairs that Output_Ok accepts: an
   --  advisory goes with Issued, Maintained, Reversed and Clearing, and with
   --  nothing else.
   function Consistent (E : Rs.RA_Event; A : Natural) return Boolean is
     ((E in Rs.Issued | Rs.Maintained | Rs.Reversed | Rs.Clearing)
      = (A /= 0));

   --  Compares every field of a frame with the hand-worked values.
   procedure Check_Frame
     (Name    : String;
      F       : Dp.Display_Frame;
      Mode    : Integer;
      Adv     : Integer;
      Rate    : Integer;
      Audio   : Integer;
      Valid   : Integer;
      Class   : Integer;
      Slant   : Integer;
      Rel     : Integer;
      Bearing : Integer)
   is
   begin
      Check (Name & ": frame is well formed", Dp.Is_Well_Formed (F));
      Expect (Name & ": mode", Integer (F.Mode), Mode);
      Expect (Name & ": advisory", Integer (F.Advisory), Adv);
      Expect (Name & ": rate", Integer (F.Target_Rate_Fpm), Rate);
      Expect (Name & ": audio", Integer (F.Audio), Audio);
      Expect (Name & ": intruder valid", Integer (F.Intruder_Valid), Valid);
      Expect (Name & ": class", Integer (F.Intruder_Class), Class);
      Expect (Name & ": slant", Integer (F.Slant_Ft), Slant);
      Expect (Name & ": relative altitude", Integer (F.Rel_Alt_Ft), Rel);
      Expect (Name & ": bearing", Integer (F.Bearing_Cdeg), Bearing);
      Expect (Name & ": reserved",
              Integer (F.Reserved8) + Integer (F.Reserved16), 0);
   end Check_Frame;

   --  Group: Advisory_Ok and Output_Ok

   procedure Test_Inputs is
      Bad_Sense   : constant Rg.Advisory :=
        (Kind => Rg.Climb, Sense => Ty.Downward,
         Target_Rate => Tcas.Config.RA_Target_Rate_Fpm);
      Bad_Rate    : constant Rg.Advisory :=
        (Kind => Rg.Climb, Sense => Ty.Upward, Target_Rate => 1_000);
      Bad_Descend : constant Rg.Advisory :=
        (Kind => Rg.Descend, Sense => Ty.Downward, Target_Rate => 1_500);
      Bad_None_S  : constant Rg.Advisory :=
        (Kind => Rg.No_Advisory, Sense => Ty.Upward, Target_Rate => 0);
      Bad_None_R  : constant Rg.Advisory :=
        (Kind => Rg.No_Advisory, Sense => Ty.No_Sense, Target_Rate => 100);
   begin
      Check ("advisory ok: none", Ds.Advisory_Ok (No_Adv));
      Check ("advisory ok: climb", Ds.Advisory_Ok (Climb_Adv));
      Check ("advisory ok: descend", Ds.Advisory_Ok (Descend_Adv));
      Check ("advisory ok: climb with a downward sense is refused",
             not Ds.Advisory_Ok (Bad_Sense));
      Check ("advisory ok: climb at 1 000 ft/min is refused",
             not Ds.Advisory_Ok (Bad_Rate));
      Check ("advisory ok: descend at +1 500 ft/min is refused",
             not Ds.Advisory_Ok (Bad_Descend));
      Check ("advisory ok: none with an upward sense is refused",
             not Ds.Advisory_Ok (Bad_None_S));
      Check ("advisory ok: none with a rate is refused",
             not Ds.Advisory_Ok (Bad_None_R));

      Check ("output ok: no event, no advisory, nothing selected",
             Ds.Output_Ok (Make_Output (2, Rs.No_Event, No_Adv, 0,
                                        Ty.Other_Traffic)));
      Check ("output ok: issued climb, track 60",
             Ds.Output_Ok (Make_Output (5, Rs.Issued, Climb_Adv, 60,
                                        Ty.Resolution_Advisory)));
      Check ("output ok: cleared, no advisory",
             Ds.Output_Ok (Make_Output (5, Rs.Cleared, No_Adv, 0,
                                        Ty.Other_Traffic)));
      Check ("output ok: level 1 is refused",
             not Ds.Output_Ok (Make_Output (1, Rs.No_Event, No_Adv, 0,
                                            Ty.Other_Traffic)));
      Check ("output ok: issued with no advisory is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.Issued, No_Adv, 5,
                                            Ty.Resolution_Advisory)));
      Check ("output ok: maintained with no advisory is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.Maintained, No_Adv, 5,
                                            Ty.Resolution_Advisory)));
      Check ("output ok: no event with an advisory is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.No_Event, Climb_Adv, 5,
                                            Ty.Traffic_Advisory)));
      Check ("output ok: cleared with an advisory is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.Cleared, Descend_Adv, 5,
                                            Ty.Traffic_Advisory)));
      Check ("output ok: selected track 61 is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.No_Event, No_Adv, 61,
                                            Ty.Traffic_Advisory)));
      Check ("output ok: a bad advisory is refused",
             not Ds.Output_Ok (Make_Output (5, Rs.Issued, Bad_Sense, 5,
                                            Ty.Resolution_Advisory)));
   end Test_Inputs;

   --  Group: Mode_Of

   procedure Test_Mode is
      Combos : Natural := 0;
      Wrong  : Natural := 0;
   begin
      --  by hand, no advisory
      Expect ("mode: level 1, no advisory",
              Integer (Ds.Mode_Of (1, No_Adv)), 0);
      Expect ("mode: level 2, no advisory",
              Integer (Ds.Mode_Of (2, No_Adv)), 1);
      Expect ("mode: level 3, no advisory",
              Integer (Ds.Mode_Of (3, No_Adv)), 2);
      Expect ("mode: level 7, no advisory",
              Integer (Ds.Mode_Of (7, No_Adv)), 2);

      --  an advisory wins over the level (rule R3): level 1 and 2 too
      Expect ("mode: level 1, climb", Integer (Ds.Mode_Of (1, Climb_Adv)), 2);
      Expect ("mode: level 2, climb", Integer (Ds.Mode_Of (2, Climb_Adv)), 2);
      Expect ("mode: level 2, descend",
              Integer (Ds.Mode_Of (2, Descend_Adv)), 2);

      --  sweep: 7 levels x 3 advisories = 21
      for L in 1 .. 7 loop
         for A in 0 .. 2 loop
            declare
               Want : constant Integer :=
                 (if A /= 0 then 2 else Mode_Table (L));
               Got  : constant Integer :=
                 Integer (Ds.Mode_Of (Ty.Sensitivity_Level (L), Advs (A)));
            begin
               Combos := Combos + 1;
               if Got /= Want then
                  Wrong := Wrong + 1;
               end if;
            end;
         end loop;
      end loop;

      Expect ("mode sweep: combinations", Combos, 21);
      Expect ("mode sweep: wrong", Wrong, 0);
   end Test_Mode;

   --  Group: Audio_Of

   procedure Audio_Case
     (Name     : String;
      E        : Rs.RA_Event;
      A        : Natural;
      Shown    : Boolean;
      C        : Ty.Threat_Class;
      P        : Ty.Threat_Class;
      Expected : Integer) is
   begin
      Expect (Name, Integer (Ds.Audio_Of (E, Advs (A), Shown, C, P)), Expected);
   end Audio_Case;

   procedure Test_Audio is
   begin
      --  decision 1: Cleared, whatever else
      Audio_Case ("audio: cleared", Rs.Cleared, 0, False,
                  Ty.Other_Traffic, Ty.Other_Traffic, 6);
      Audio_Case ("audio: cleared beats a traffic onset", Rs.Cleared, 0, True,
                  Ty.Traffic_Advisory, Ty.Other_Traffic, 6);

      --  decisions 2 and 3: reversal
      Audio_Case ("audio: reversed climb", Rs.Reversed, 1, True,
                  Ty.Resolution_Advisory, Ty.Resolution_Advisory, 4);
      Audio_Case ("audio: reversed descend", Rs.Reversed, 2, True,
                  Ty.Resolution_Advisory, Ty.Resolution_Advisory, 5);

      --  decisions 4 and 5: issued
      Audio_Case ("audio: issued climb", Rs.Issued, 1, True,
                  Ty.Resolution_Advisory, Ty.Traffic_Advisory, 2);
      Audio_Case ("audio: issued descend", Rs.Issued, 2, True,
                  Ty.Resolution_Advisory, Ty.Traffic_Advisory, 3);
      Audio_Case ("audio: issued climb beats a traffic onset", Rs.Issued, 1,
                  True, Ty.Traffic_Advisory, Ty.Other_Traffic, 2);

      --  decision 6: the traffic phrase, at the onset only
      Audio_Case ("audio: traffic onset after other", Rs.No_Event, 0, True,
                  Ty.Traffic_Advisory, Ty.Other_Traffic, 1);
      Audio_Case ("audio: traffic onset after proximate", Rs.No_Event, 0, True,
                  Ty.Traffic_Advisory, Ty.Proximate_Traffic, 1);
      Audio_Case ("audio: no phrase when it was a traffic advisory",
                  Rs.No_Event, 0, True, Ty.Traffic_Advisory,
                  Ty.Traffic_Advisory, 0);
      Audio_Case ("audio: no phrase when it was a resolution advisory",
                  Rs.No_Event, 0, True, Ty.Traffic_Advisory,
                  Ty.Resolution_Advisory, 0);
      Audio_Case ("audio: nothing shown, no phrase", Rs.No_Event, 0, False,
                  Ty.Traffic_Advisory, Ty.Other_Traffic, 0);
      Audio_Case ("audio: proximate is not announced", Rs.No_Event, 0, True,
                  Ty.Proximate_Traffic, Ty.Other_Traffic, 0);
      Audio_Case ("audio: other is not announced", Rs.No_Event, 0, True,
                  Ty.Other_Traffic, Ty.Other_Traffic, 0);
      Audio_Case ("audio: a resolution class is not a traffic phrase",
                  Rs.No_Event, 0, True, Ty.Resolution_Advisory,
                  Ty.Other_Traffic, 0);

      --  a held advisory is not announced again (rule R4) ...
      Audio_Case ("audio: maintained climb, resolution class", Rs.Maintained,
                  1, True, Ty.Resolution_Advisory, Ty.Resolution_Advisory, 0);
      Audio_Case ("audio: clearing descend, resolution class", Rs.Clearing,
                  2, True, Ty.Resolution_Advisory, Ty.Resolution_Advisory, 0);

      --  ... except the known simplification (rule T4): a traffic onset can
      --  be announced while an advisory is held
      Audio_Case ("audio: maintained climb with a traffic onset",
                  Rs.Maintained, 1, True, Ty.Traffic_Advisory,
                  Ty.Other_Traffic, 1);
      Audio_Case ("audio: clearing descend with a traffic onset",
                  Rs.Clearing, 2, True, Ty.Traffic_Advisory,
                  Ty.Other_Traffic, 1);
   end Test_Audio;

   procedure Test_Audio_Sweep is
      type Hist_Array is array (0 .. 6) of Natural;

      Hist     : Hist_Array := (others => 0);
      Expected : constant Hist_Array := (0 => 270, 1 => 18, others => 32);
      Combos   : Natural := 0;
      Wrong    : Natural := 0;
      Allowed  : Boolean;
   begin
      for E in Rs.RA_Event loop
         for A in 0 .. 2 loop
            --  the precondition of Audio_Of
            Allowed :=
              (if E in Rs.Issued | Rs.Reversed then A /= 0)
              and then (if E = Rs.Cleared then A = 0);

            if Allowed then
               for Shown in Boolean loop
                  for C in Ty.Threat_Class loop
                     for P in Ty.Threat_Class loop
                        declare
                           Got  : constant Integer :=
                             Integer (Ds.Audio_Of (E, Advs (A), Shown, C, P));
                           Want : constant Integer :=
                             Oracle_Audio (E, A, Shown, C, P);
                        begin
                           Combos := Combos + 1;
                           if Got /= Want then
                              Wrong := Wrong + 1;
                           end if;
                           if Got in Hist'Range then
                              Hist (Got) := Hist (Got) + 1;
                           end if;
                        end;
                     end loop;
                  end loop;
               end loop;
            end if;
         end loop;
      end loop;

      Expect ("audio sweep: combinations", Combos, 448);
      Expect ("audio sweep: wrong", Wrong, 0);

      if Hist /= Expected then
         Ada.Text_IO.Put_Line ("audio sweep: histogram differs");
         for H in Hist_Array'Range loop
            Ada.Text_IO.Put_Line
              ("  audio" & Integer'Image (H)
               & ": got" & Natural'Image (Hist (H))
               & ", expected" & Natural'Image (Expected (H)));
         end loop;
      end if;

      Check ("audio sweep: histogram of the phrases", Hist = Expected);
   end Test_Audio_Sweep;

   --  Group: Init

   procedure Test_Init is
      S : Ds.Formatter_State := (Prev_Class => Ty.Resolution_Advisory);
   begin
      Ds.Init (S);
      Check ("init: the previous class is Other_Traffic",
             S.Prev_Class = Ty.Other_Traffic);
   end Test_Init;

   --  Group: Format, by hand

   procedure Test_Format_Hand is
      Table : constant Tr.Track_Table := Make_Table;
      Own   : constant Sc.Ownship_Data := Own_Alt (True, 10_000);
      S     : Ds.Formatter_State;
      F     : Dp.Display_Frame;
   begin
      Ds.Init (S);

      --  A: a traffic advisory begins. Level 5 (TA and RA mode), track 5:
      --  slant 12 000, bearing 9 000, 10 500 - 10 000 = +500 ft, class 2.
      --  Phrase 1, and the class is remembered
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.No_Event, No_Adv, 5, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt A traffic onset", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 1, Valid => 1,
                   Class => 2, Slant => 12_000, Rel => 500, Bearing => 9_000);
      Check ("fmt A: class remembered", S.Prev_Class = Ty.Traffic_Advisory);

      --  A2: the same again. No phrase (it was already a traffic advisory)
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.No_Event, No_Adv, 5, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt A2 traffic held", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 0, Valid => 1,
                   Class => 2, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  B: a climb is issued, class 3. Rate +1 500, phrase 2
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.Issued, Climb_Adv, 5,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt B climb issued", F,
                   Mode => 2, Adv => 1, Rate => 1_500, Audio => 2, Valid => 1,
                   Class => 3, Slant => 12_000, Rel => 500, Bearing => 9_000);
      Check ("fmt B: class remembered",
             S.Prev_Class = Ty.Resolution_Advisory);

      --  B2: maintained. Same advisory, no phrase
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.Maintained, Climb_Adv, 5,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt B2 climb maintained", F,
                   Mode => 2, Adv => 1, Rate => 1_500, Audio => 0, Valid => 1,
                   Class => 3, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  C: reversed to a descend. Rate -1 500, phrase 5
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.Reversed, Descend_Adv, 5,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt C reversed to descend", F,
                   Mode => 2, Adv => 2, Rate => -1_500, Audio => 5, Valid => 1,
                   Class => 3, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  D: the threat is quiet, the advisory is held. No phrase
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.Clearing, Descend_Adv, 5,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt D clearing, held", F,
                   Mode => 2, Adv => 2, Rate => -1_500, Audio => 0, Valid => 1,
                   Class => 3, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  E: cleared. "Clear of conflict", nothing selected, all intruder
      --  fields zero, the memory goes back to Other_Traffic
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.Cleared, No_Adv, 0, Ty.Other_Traffic), F);
      Check_Frame ("fmt E cleared", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 6, Valid => 0,
                   Class => 0, Slant => 0, Rel => 0, Bearing => 0);
      Check ("fmt E: memory is Other_Traffic",
             S.Prev_Class = Ty.Other_Traffic);

      --  H: after the gap, the traffic phrase plays again
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.No_Event, No_Adv, 5, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt H traffic onset after a gap", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 1, Valid => 1,
                   Class => 2, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  I: the selected aircraft changes between two traffic advisories:
      --  no new phrase (known simplification, rule T4). Track 6: slant
      --  20 000, bearing 18 000, 9 000 - 10 000 = -1 000 ft
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.No_Event, No_Adv, 6, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt I another traffic aircraft", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 0, Valid => 1,
                   Class => 2, Slant => 20_000, Rel => -1_000,
                   Bearing => 18_000);
   end Test_Format_Hand;

   procedure Test_Format_Hand_More is
      Table : constant Tr.Track_Table := Make_Table;
      Own   : constant Sc.Ownship_Data := Own_Alt (True, 10_000);
      S     : Ds.Formatter_State;
      F     : Dp.Display_Frame;
   begin
      --  F: level 2 (pressure altitude lost), nothing happening: TA only
      Ds.Init (S);
      Ds.Format (S, Own, Table,
                 Make_Output (2, Rs.No_Event, No_Adv, 0, Ty.Other_Traffic), F);
      Check_Frame ("fmt F level 2, quiet", F,
                   Mode => 1, Adv => 0, Rate => 0, Audio => 0, Valid => 0,
                   Class => 0, Slant => 0, Rel => 0, Bearing => 0);

      --  G: level 2 while an RA is held: the advisory wins, mode TA and RA
      Ds.Init (S);
      Ds.Format (S, Own, Table,
                 Make_Output (2, Rs.Clearing, Climb_Adv, 5,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt G level 2, advisory held", F,
                   Mode => 2, Adv => 1, Rate => 1_500, Audio => 0, Valid => 1,
                   Class => 3, Slant => 12_000, Rel => 500, Bearing => 9_000);

      --  L: nothing selected, but a class is given: the class is ignored
      Ds.Init (S);
      Ds.Format (S, Own, Table,
                 Make_Output (5, Rs.No_Event, No_Adv, 0,
                              Ty.Resolution_Advisory),
                 F);
      Check_Frame ("fmt L class ignored when nothing is selected", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 0, Valid => 0,
                   Class => 0, Slant => 0, Rel => 0, Bearing => 0);
      Check ("fmt L: memory is Other_Traffic",
             S.Prev_Class = Ty.Other_Traffic);

      --  J: the pressure altitude is not valid. The decoder published
      --  0 ft, and the relative altitude is computed against it (known
      --  simplification, rule T4): 10 500 - 0
      Ds.Init (S);
      Ds.Format (S, Own_Alt (False, 0), Table,
                 Make_Output (2, Rs.No_Event, No_Adv, 5, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt J ownship altitude invalid", F,
                   Mode => 1, Adv => 0, Rate => 0, Audio => 1, Valid => 1,
                   Class => 2, Slant => 12_000, Rel => 10_500,
                   Bearing => 9_000);

      --  K: the extremes of the frame. Track 60 against an ownship at
      --  -1 200 ft: 126 700 - (-1 200) = +127 900, the largest difference
      Ds.Init (S);
      Ds.Format (S, Own_Alt (True, -1_200), Table,
                 Make_Output (7, Rs.No_Event, No_Adv, 60, Ty.Traffic_Advisory),
                 F);
      Check_Frame ("fmt K largest positive difference", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 1, Valid => 1,
                   Class => 2, Slant => 150_000, Rel => 127_900,
                   Bearing => 35_999);

      --  K2: track 1 against an ownship at 126 700 ft:
      --  -1 200 - 126 700 = -127 900, the largest negative difference
      Ds.Init (S);
      Ds.Format (S, Own_Alt (True, 126_700), Table,
                 Make_Output (7, Rs.No_Event, No_Adv, 1, Ty.Proximate_Traffic),
                 F);
      Check_Frame ("fmt K2 largest negative difference", F,
                   Mode => 2, Adv => 0, Rate => 0, Audio => 0, Valid => 1,
                   Class => 1, Slant => 0, Rel => -127_900, Bearing => 0);
   end Test_Format_Hand_More;

   --  Group: Format, sweep over every combination that the preconditions allow

   procedure Test_Format_Sweep is
      Table : constant Tr.Track_Table := Make_Table;
      Sels  : constant array (1 .. 5) of Natural := (0, 1, 5, 6, 60);

      Combos  : Natural := 0;
      Bad_F   : Natural := 0;
      Bad_S   : Natural := 0;
      Printed : Boolean := False;
   begin
      for Level in 2 .. 7 loop
         for E in Rs.RA_Event loop
            for A in 0 .. 2 loop
               if Consistent (E, A) then
                  for Sel of Sels loop
                     for C in Ty.Threat_Class loop
                        for P in Ty.Threat_Class loop
                           for Own_Valid in Boolean loop
                              declare
                                 S    : Ds.Formatter_State :=
                                   (Prev_Class => P);
                                 F    : Dp.Display_Frame;
                                 Want : constant Dp.Display_Frame :=
                                   Expected_Frame
                                     (Level, A, E, Sel, C, P, Own_Valid);
                                 Want_Prev : constant Ty.Threat_Class :=
                                   (if Sel /= 0 then C else Ty.Other_Traffic);
                              begin
                                 Ds.Format
                                   (S, Own_Set (Own_Valid), Table,
                                    Make_Output (Level, E, Advs (A), Sel, C),
                                    F);

                                 Combos := Combos + 1;

                                 if F /= Want
                                   or else not Dp.Is_Well_Formed (F)
                                 then
                                    Bad_F := Bad_F + 1;
                                    if not Printed then
                                       Printed := True;
                                       Ada.Text_IO.Put_Line
                                         ("sweep first mismatch: level"
                                          & Integer'Image (Level) & ", "
                                          & Rs.RA_Event'Image (E)
                                          & ", advisory" & Integer'Image (A)
                                          & ", selected" & Integer'Image (Sel)
                                          & ", class "
                                          & Ty.Threat_Class'Image (C)
                                          & ", previous "
                                          & Ty.Threat_Class'Image (P)
                                          & ", ownship valid "
                                          & Boolean'Image (Own_Valid));
                                    end if;
                                 end if;

                                 if S.Prev_Class /= Want_Prev then
                                    Bad_S := Bad_S + 1;
                                 end if;
                              end;
                           end loop;
                        end loop;
                     end loop;
                  end loop;
               end if;
            end loop;
         end loop;
      end loop;

      Expect ("format sweep: frames", Combos, 9_600);
      Expect ("format sweep: wrong frames", Bad_F, 0);
      Expect ("format sweep: wrong memory", Bad_S, 0);
   end Test_Format_Sweep;

begin
   Test_Inputs;
   Test_Mode;
   Test_Audio;
   Test_Audio_Sweep;
   Test_Init;
   Test_Format_Hand;
   Test_Format_Hand_More;
   Test_Format_Sweep;

   Ada.Text_IO.Put_Line
     ("test_display:" & Natural'Image (Total) & " checks,"
      & Natural'Image (Failed) & " failed");

   if Failed > 0 then
      Ada.Text_IO.Put_Line ("FAIL");
      Ada.Command_Line.Set_Exit_Status (Ada.Command_Line.Failure);
   else
      Ada.Text_IO.Put_Line ("OK");
   end if;
end Test_Display;