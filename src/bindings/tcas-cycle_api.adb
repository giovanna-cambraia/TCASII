--  ===========================================================================
--  TCAS II - Traffic Alert and Collision Avoidance System
--  ===========================================================================
--  File        : src/bindings/tcas-cycle_api.adb
--  Module      : C-facing API of the SPARK core (body)
--  Language    : Ada 2012 / SPARK 2014
--  Assurance   : DO-178C Software Level B (target)
--  Partition   : boundary between P1 (C executive) and P2, P3, P4 (SPARK)
--  Requirements: REQ-001, REQ-002, REQ-003 (placeholder IDs)
--
--  PURPOSE
--    Implements the five calls of tcas-cycle_api.ads. The specification
--    holds the contracts, the status codes and the reasons. This body is
--    the glue: decode, parse, run, format, and the refusals.
--
--  HOW THE BODY KEEPS THE RULES OF THE SPECIFICATION
--    R1 no state       there is no package variable; every object is in
--                      Context or a local of one call
--    R2 no pointers    no access type, no address, no conversion
--    R3 fail closed    every refusal of Format writes Blank_Frame
--    R4 no stale data  Ownship empties the ownship data, the replies and
--                      the Fresh flag before it reads its arguments. Run
--                      copies the ownship data to Used_Own (Format needs
--                      the altitude of THIS cycle), then empties Own and
--                      the replies
--    R5 check first    every call starts with Is_Ready (Ctx)
--    R6 bounded        one loop, over Word_Index, 128 iterations at most
--    R7 well formed    Format either calls Display.Format, whose
--                      postcondition says so, or writes Blank_Frame
--    R8 24-bit address checked before the conversion
--    R9 saturation     Sat_Inc
--
--  HOW THE ARINC 429 WORDS ARE USED (Ownship)
--    Each of the first Count words goes to the three decoders. A decoder
--    answers Decoded only for its own label, so at most one of them takes
--    the word. The last decoded word of a label wins. A value that no word
--    delivered stays invalid, and an invalid pressure altitude gives the
--    fail-safe level (Tcas.Sensitivity).
--
--  WHAT THE PROOFS NEED (for the reader of the GNATprove report)
--    * Run_Cycle precondition: Is_Ready gives the RA consistency, and the
--      slice Replies (1 .. Reply_Count) has at most 256 entries.
--    * Display.Format precondition: Output_Ok and Selected_Ok are tested
--      at run time just before the call.
--    * Blank_Frame passes Display_Port.Is_Well_Formed: every field is a
--      static constant, so the prover can evaluate it.
--    * Ownship loop: it changes only the local O, never Ctx.
--
--  MISRA / SPARK NOTES
--    * SPARK_Mode is On for the whole body except the two size functions.
--    * No deviations are requested by this body.

pragma SPARK_Mode (On);

with Tcas.A429_Decoder;
with Tcas.Modes_Parser;
with Tcas.RA;
with Tcas.Tracker;
with Tcas.Types; use Tcas.Types;

package body Tcas.Cycle_Api is

   package Dec renames Tcas.A429_Decoder;
   package Prs renames Tcas.Modes_Parser;
   package Tr renames Tcas.Tracker;

   use type Dec.Decode_Status;
   use type Prs.Parse_Status;
   use type Tr.Track_State;

   --  Constants

   --  Largest Mode S address: 24 bits (rule R8).
   Max_Address : constant U32 := 16#FF_FFFF#;

   --  Largest elapsed time that fits Tcas.Types.Time_Ms.
   Max_Elapsed : constant U32 := U32 (Time_Ms'Last);

   --  No ownship data at all: both altitudes and the rate invalid.
   Empty_Own : constant Sc.Ownship_Data :=
     (Pressure   => (Valid => False, Value => 0),
      Radio      => (Valid => False, Value => 0),
      Rate_Valid => False,
      Rate       => 0);

   --  The output of a cycle that never ran (the defaults of Cycle_Output).
   Empty_Output : constant Sc.Cycle_Output :=
     (Level          => SL_Fail_Safe,
      Event          => Rs.No_Event,
      Adv            => (Kind        => Tcas.RA.No_Advisory,
                         Sense       => No_Sense,
                         Target_Rate => 0),
      Selected       => Tr.No_Track,
      Selected_Class => Other_Traffic,
      Dropped        => 0,
      Rejected       => 0);

   --  Helpers

   --  Saturating increment (rule R9).
   function Sat_Inc (N : Natural) return Natural is
     (if N = Natural'Last then N else N + 1)
   with Global => null;

   --  True when the selected track of the last Run, if any, is an active
   --  one. The range test makes the table index safe by itself.
   function Selected_Ok (Ctx : Context) return Boolean is
     (Ctx.Output.Selected = Tr.No_Track
      or else
        (Ctx.Output.Selected <= Max_Tracks
         and then Ctx.Cycle.Table (Ctx.Output.Selected).State = Tr.Active))
   with Global => null;

   --  Init

   procedure Init (Ctx : out Context; Status : out U8) is
   begin
      Sc.Init (Ctx.Cycle);
      Ds.Init (Ctx.Fmt);
      Ctx.Own                  := Empty_Own;
      Ctx.Used_Own             := Empty_Own;
      Ctx.Replies              := (others => Prs.Zero_Measurement);
      Ctx.Reply_Count          := 0;
      Ctx.Output               := Empty_Output;
      Ctx.Parse_Rejected_Total := 0;
      Ctx.Buffer_Dropped_Total := 0;
      Ctx.Fresh                := False;
      Ctx.Ready                := True;
      Status                   := Status_OK;
   end Init;

   --  Ownship (begins the cycle, then decodes)

   procedure Ownship
     (Ctx    : in out Context;
      Words  : Word_Array;
      Count  : U32;
      Status : out U8)
   is
      O : Sc.Ownship_Data := Empty_Own;
      P : Dec.Altitude_Result;
      R : Dec.Altitude_Result;
      A : Dec.Vertical_Rate_Result;
   begin
      if not Is_Ready (Ctx) then
         Status := Status_Not_Initialized;
      else
         --  rule R4: the cycle begins here, before any argument is read
         Ctx.Own         := Empty_Own;
         Ctx.Reply_Count := 0;
         Ctx.Fresh       := False;

         if Count > Max_Words then
            Status := Status_Bad_Argument;
         else
            for I in Word_Index loop
               exit when U32 (I) >= Count;

               P := Dec.Decode_Pressure_Altitude (Words (I));
               R := Dec.Decode_Radio_Altitude (Words (I));
               A := Dec.Decode_Altitude_Rate (Words (I));

               if P.Status = Dec.Decoded then
                  O.Pressure := (Valid => True, Value => P.Value);
               end if;

               if R.Status = Dec.Decoded then
                  O.Radio := (Valid => True, Value => R.Value);
               end if;

               if A.Status = Dec.Decoded then
                  O.Rate_Valid := True;
                  O.Rate       := A.Value;
               end if;
            end loop;

            Ctx.Own := O;
            Status  := Status_OK;
         end if;
      end if;
   end Ownship;

   --  Add_Reply

   procedure Add_Reply
     (Ctx      : in out Context;
      Reply    : Mp.Frame;
      Expected : U32;
      Status   : out U8)
   is
      Result : Prs.Parse_Result;
   begin
      if not Is_Ready (Ctx) then
         Status := Status_Not_Initialized;
      elsif Expected > Max_Address then
         Status := Status_Bad_Argument;
      else
         Result := Prs.Parse (Reply, Mode_S_Address (Expected));

         if Result.Status /= Prs.Parsed then
            Ctx.Parse_Rejected_Total := Sat_Inc (Ctx.Parse_Rejected_Total);
            Status := Status_Reply_Rejected;
         elsif Ctx.Reply_Count = Reply_Total'Last then
            Ctx.Buffer_Dropped_Total := Sat_Inc (Ctx.Buffer_Dropped_Total);
            Status := Status_Buffer_Full;
         else
            Ctx.Reply_Count := Ctx.Reply_Count + 1;
            Ctx.Replies (Ctx.Reply_Count) := Result.Value;
            Status := Status_OK;
         end if;
      end if;
   end Add_Reply;

   --  Run

   procedure Run
     (Ctx        : in out Context;
      Elapsed_Ms : U32;
      Status     : out U8)
   is
      Elapsed : constant Time_Ms :=
        Time_Ms (U32'Min (Elapsed_Ms, Max_Elapsed));
   begin
      if not Is_Ready (Ctx) then
         Status := Status_Not_Initialized;
      else
         Sc.Run_Cycle
           (C       => Ctx.Cycle,
            Own     => Ctx.Own,
            Replies => Ctx.Replies (1 .. Ctx.Reply_Count),
            Elapsed => Elapsed,
            Output  => Ctx.Output);

         --  rule R4: the inputs are consumed. Format keeps the ownship
         --  data of this cycle in Used_Own.
         Ctx.Used_Own    := Ctx.Own;
         Ctx.Own         := Empty_Own;
         Ctx.Reply_Count := 0;

         if Ds.Output_Ok (Ctx.Output) then
            Ctx.Fresh := True;
            Status    := Status_OK;
         else
            Ctx.Fresh := False;
            Status    := Status_Output_Inconsistent;
         end if;
      end if;
   end Run;

   --  Format

   procedure Format
     (Ctx    : in out Context;
      Frame  : out Dp.Display_Frame;
      Status : out U8)
   is
   begin
      pragma Assert (Dp.Is_Well_Formed (Blank_Frame));

      if not Is_Ready (Ctx) then
         Frame  := Blank_Frame;
         Status := Status_Not_Initialized;
      elsif not Ctx.Fresh then
         Frame  := Blank_Frame;
         Status := Status_No_Result;
      else
         --  one Run is formatted once, whatever happens next
         Ctx.Fresh := False;

         if Ds.Output_Ok (Ctx.Output) and then Selected_Ok (Ctx) then
            Ds.Format
              (S      => Ctx.Fmt,
               Own    => Ctx.Used_Own,
               Table  => Ctx.Cycle.Table,
               Output => Ctx.Output,
               Frame  => Frame);
            Status := Status_OK;
         else
            Frame  := Blank_Frame;
            Status := Status_Output_Inconsistent;
         end if;
      end if;
   end Format;

   --  Size and alignment of Context, for the boot check of the C side

   function Context_Size return U32 is
      pragma SPARK_Mode (Off);
   begin
      return U32 (((Context'Size + 63) / 64) * 8);
   end Context_Size;

   function Context_Alignment return U32 is
      pragma SPARK_Mode (Off);
   begin
      return U32 (Context'Alignment);
   end Context_Alignment;

end Tcas.Cycle_Api;