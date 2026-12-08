--  ===========================================================================
--  TCAS II - Traffic Alert and Collision Avoidance System
--  ===========================================================================
--  File        : src/bindings/tcas-cycle_api.ads
--  Module      : C-facing API of the SPARK core (specification)
--  Language    : Ada 2012 / SPARK 2014
--  Assurance   : DO-178C Software Level B (target)
--  Partition   : boundary between P1 (C executive) and P2, P3, P4 (SPARK)
--  Requirements: REQ-001, REQ-002, REQ-003 (placeholder IDs)
--
--  PURPOSE
--    The cyclic executive (C, tcas_exec.c) owns the clock, the drivers and
--    the watchdog. The SPARK core owns the decoders, the tracker, the
--    threat logic, the RA life cycle and the formatter. This package is the
--    ONLY door between them: five calls that C can make, one per step of
--    the 1 000 ms cycle, plus two that report the size of the context.
--
--    The calls take the frames that the C drivers left in DATA_DRV
--    (Tcas.A429_Port.Word, Tcas.Modes_Port.Frame) and read them in place.
--    They give back the frame for the display driver
--    (Tcas.Display_Port.Display_Frame), written in place. Nothing is
--    copied through a second layout.
--
--  WHY THE STATE IS A CONTEXT OWNED BY C
--    Everything the core remembers between calls (track table, RA life
--    cycle, the ownship data and replies of the cycle in progress, the
--    formatter memory) lives in ONE value, Context. The C executive
--    allocates it in DATA_CORE (privileged memory, closed to the drivers)
--    and passes it to every call. Consequences:
--      * this package has no state of its own, so every subprogram has
--        Global => null and nothing has to be elaborated at start-up;
--      * the layout of Context is private to Ada: C sees a block of bytes,
--        whose size and alignment it asks from tcas_cycle_ctx_size and
--        tcas_cycle_ctx_align at boot and compares with its own buffer.
--
--  HOW ONE CYCLE USES THE API (the executive, once per 1 000 ms)
--    window        the executive does                  Ada call
--    boot          check size and alignment            Context_Size, _Align
--    boot          prepare the context                 Init
--    0..150 ms     drain ARINC 429 into words[]        Ownship
--    150..450 ms   per reply: receive one frame        Add_Reply
--    450..900 ms   threats, advisory                   Run
--    900..1000 ms  show the frame, or the FAIL         Format
--                  annunciation if Format refused
--
--  C NAMES (the twin header tcas_cycle_api.h declares these)
--    Init              tcas_cycle_init
--    Ownship           tcas_cycle_ownship
--    Add_Reply         tcas_cycle_add_reply
--    Run               tcas_cycle_run
--    Format            tcas_cycle_format
--    Context_Size      tcas_cycle_ctx_size
--    Context_Alignment tcas_cycle_ctx_align
--
--  STATUS CODES (every call returns one in its Status parameter; the C
--  twin TCAS_CYCLE_* has the same values)
--    0  Status_OK                   the call did its job
--    1  Status_Not_Initialized      context not ready: nothing was changed
--    2  Status_Bad_Argument         a count or an address out of range
--    3  Status_Reply_Rejected       the parser refused this reply
--    4  Status_Buffer_Full          a valid reply was dropped, no room
--    5  Status_Output_Inconsistent  the cycle output is not usable
--    6  Status_No_Result            Format without a Run in this cycle
--  After Format returns anything but Status_OK, the executive MUST call the
--  FAIL annunciation of the display driver: no result always ends in an
--  annunciated failure, never in a stale display.
--
--  DESIGN RULES (each one maps to a SPARK or DO-178C argument)
--    R1  No package state and no elaboration code. All state is in Context,
--        owned by the caller (the same pattern as Tcas.Tracker).
--    R2  No access types, no System.Address, no Unchecked_Conversion. The
--        C pointers arrive as by-reference parameters of Convention C
--        record and array types (RM B.3), so the whole body stays in
--        SPARK. The price: Ada cannot test them for NULL, so the C side
--        must never pass NULL (open item).
--    R3  FAIL CLOSED. On any refusal the frame given back by Format is
--        Blank_Frame and the status is not Status_OK; the cycle data of
--        an incomplete cycle is never used.
--    R4  NO STALE DATA. Ownship begins the cycle: it invalidates the
--        ownship data, clears the replies and the Fresh flag, BEFORE it
--        looks at its arguments. Run keeps a copy of the ownship data in
--        Used_Own (Format needs the altitude of THIS cycle), then consumes
--        the ownship data and the replies. A cycle in which a phase is
--        skipped therefore sees an invalid pressure altitude (sensitivity
--        level 2) or no traffic, never the data of the previous cycle.
--    R5  Check before use. Every call starts with Is_Ready (Ctx), so a
--        context that was never initialized, or whose RA state is not
--        consistent, is refused instead of used. This also gives the
--        prover the precondition of Tcas.Scheduler.Run_Cycle.
--    R6  Bounded execution. The only loops run over at most Max_Words (128)
--        words; each reply is parsed once. No recursion. The cost of every
--        call has a known upper limit.
--    R7  A formatted frame always passes Display_Port.Is_Well_Formed. This
--        is a postcondition of Format, true on every path including the
--        refusals.
--    R8  The 24-bit address that the executive passes is checked before it
--        becomes a Mode_S_Address; a larger value is Status_Bad_Argument.
--    R9  Counters saturate at Natural'Last and never wrap.
--
--  ORDER OF CHECKS (the first failure wins, so the cause is stable)
--    Init
--      none: always Status_OK
--    Ownship
--      1 Is_Ready (Ctx)                         Status_Not_Initialized
--      2 the cycle begins (R4); no status
--      3 Count <= Max_Words                     Status_Bad_Argument
--    Add_Reply
--      1 Is_Ready (Ctx)                         Status_Not_Initialized
--      2 Expected <= 16#FF_FFFF#                Status_Bad_Argument
--      3 the parser says Parsed                 Status_Reply_Rejected
--      4 room in the reply buffer               Status_Buffer_Full
--    Run
--      1 Is_Ready (Ctx)                         Status_Not_Initialized
--      2 Run_Cycle, inputs consumed (R4)
--      3 Display.Output_Ok (Output)             Status_Output_Inconsistent
--    Format
--      1 Is_Ready (Ctx)                         Status_Not_Initialized
--      2 a Run happened since the last Format   Status_No_Result
--      3 Output_Ok, selected track is active    Status_Output_Inconsistent
--    Format always clears the Fresh flag, so one Run is formatted once.
--
--  TIMING BUDGET
--    Ownship: up to 128 words, three decoders each, a few hundred
--    instructions per word. Add_Reply: one parse (CRC of at most 11 bytes).
--    Run: dominated by the reply loop of Tcas.Scheduler (256 replies, each
--    a search of the 60-slot table). Format: constant. [VERIFY] by WCET
--    analysis on the target (RISK-001).
--
--  USAGE (the C view, tcas_cycle_api.h)
--    tcas_cycle_init (&ctx, &status);
--    tcas_cycle_ownship (&ctx, words, count, &status);
--    tcas_cycle_add_reply (&ctx, &frame, expected, &status);
--    tcas_cycle_run (&ctx, elapsed_ms, &status);
--    tcas_cycle_format (&ctx, &display_frame, &status);
--    The caller must use every status (MISRA Rule 17.7).
--
--  KNOWN SIMPLIFICATIONS (open items for v2)
--    Freshness of the ownship data means "a decoded word arrived in this
--    cycle". The 200 ms age limit of Tcas.Config.Max_Sensor_Age_Ms is not
--    applied, because the words carry a cycle number, not a time. When
--    several words with the same label arrive in one cycle, the last
--    decoded one wins. The address of the aircraft that was interrogated
--    comes from the executive; this package does not decide whom to
--    interrogate. The executive must never pass NULL (rule R2). Used_Own is
--    a second copy of the ownship data, kept only for Format.
--
--  SPARK NOTES
--    * SPARK_Mode is On: the specification is inside the SPARK subset.
--    * The two size functions have SPARK_Mode Off: they report an Ada
--      attribute, which the prover cannot reason about. They are called
--      only by C, once, at boot.
--    * The body is in tcas-cycle_api.adb.
--    * No other deviations are requested by this specification.

pragma SPARK_Mode (On);

with Tcas.A429_Port;
with Tcas.Config;
with Tcas.Display;
with Tcas.Display_Port;
with Tcas.Modes_Port;
with Tcas.RA_State;
with Tcas.Scheduler;

package Tcas.Cycle_Api is

   package Ap renames Tcas.A429_Port;
   package Mp renames Tcas.Modes_Port;
   package Dp renames Tcas.Display_Port;
   package Ds renames Tcas.Display;
   package Rs renames Tcas.RA_State;
   package Sc renames Tcas.Scheduler;

   subtype U8  is Ap.U8;
   subtype U32 is Ap.U32;

   use type U8;
   use type U32;
   use type Dp.Display_Frame;

   --  Status codes (TCAS_CYCLE_* in tcas_cycle_api.h)

   Status_OK                  : constant U8 := 0;
   Status_Not_Initialized     : constant U8 := 1;
   Status_Bad_Argument        : constant U8 := 2;
   Status_Reply_Rejected      : constant U8 := 3;
   Status_Buffer_Full         : constant U8 := 4;
   Status_Output_Inconsistent : constant U8 := 5;
   Status_No_Result           : constant U8 := 6;

   --  Limits

   --  Words taken from the ARINC 429 FIFO per cycle:
   --  TCAS_A429_MAX_WORDS_PER_CYCLE in tcas_a429_drv.h.
   Max_Words : constant := 128;

   subtype Word_Index is Natural range 0 .. Max_Words - 1;

   --  The words that the C driver left in DATA_DRV. Only the first Count
   --  entries are read; the others may hold anything.
   type Word_Array is array (Word_Index) of Ap.Word
     with Convention => C;

   --  The parsed replies of the cycle in progress.
   subtype Reply_Buffer is
     Sc.Measurement_Array (1 .. Tcas.Config.Max_Replies_Per_Cycle);

   subtype Reply_Total is Natural
     range 0 .. Tcas.Config.Max_Replies_Per_Cycle;

   --  The context (owned by the caller, placed in DATA_CORE)

   --  Everything the core remembers. Call Init before anything else: a
   --  zero-filled value is NOT assumed valid (Ready is False until Init).
   --    Ready       : Init succeeded
   --    Fresh       : a Run completed and has not been formatted yet
   --    Cycle       : track table and RA life cycle (Tcas.Scheduler)
   --    Own         : decoded ownship data of the cycle in progress
   --    Used_Own    : the ownship data the last Run used (Format needs it)
   --    Replies     : parsed replies of the cycle in progress
   --    Reply_Count : how many entries of Replies are in use
   --    Fmt         : memory of the formatter (Tcas.Display)
   --    Output      : what the last Run reported
   --    *_Total     : counters, saturating
   type Context is record
      Ready                : Boolean := False;
      Fresh                : Boolean := False;
      Cycle                : Sc.Cycle_State;
      Own                  : Sc.Ownship_Data;
      Used_Own             : Sc.Ownship_Data;
      Replies              : Reply_Buffer;
      Reply_Count          : Reply_Total := 0;
      Fmt                  : Ds.Formatter_State;
      Output               : Sc.Cycle_Output;
      Parse_Rejected_Total : Natural := 0;
      Buffer_Dropped_Total : Natural := 0;
   end record;

   --  True when the context may be used (rule R5): Init ran, and the RA
   --  state obeys its invariant.
   function Is_Ready (Ctx : Context) return Boolean is
     (Ctx.Ready and then Rs.Is_Consistent (Ctx.Cycle.RA))
   with Global => null;

   --  The frame given back when Format refuses (rule R3). It passes
   --  Display_Port.Is_Well_Formed: standby, no advisory, no audio, no
   --  intruder.
   Blank_Frame : constant Dp.Display_Frame :=
     (Slant_Ft        => 0,
      Rel_Alt_Ft      => 0,
      Bearing_Cdeg    => 0,
      Target_Rate_Fpm => 0,
      Mode            => Dp.Mode_Standby,
      Advisory        => Dp.Advisory_None,
      Audio           => Dp.Audio_None,
      Intruder_Class  => Dp.Class_Other,
      Intruder_Valid  => 0,
      Reserved8       => 0,
      Reserved16      => 0);

   --  Calls (each one is exported to C, see C NAMES)

   --  Prepares the context: empty track table, no advisory, no ownship
   --  data, no replies. Always Status_OK.
   procedure Init (Ctx : out Context; Status : out U8)
   with
     Export            => True,
     Convention        => C,
     External_Name     => "tcas_cycle_init",
     Global            => null,
     Always_Terminates => True,
     Post              =>
       Status = Status_OK
       and then Is_Ready (Ctx)
       and then Ctx.Reply_Count = 0
       and then not Ctx.Fresh
       and then not Ctx.Own.Pressure.Valid
       and then not Ctx.Own.Radio.Valid
       and then not Ctx.Own.Rate_Valid;

   --  Begins a cycle (rule R4) and decodes the first Count words. A value
   --  is valid only if a decoded word with its label arrived in this call.
   procedure Ownship
     (Ctx    : in out Context;
      Words  : Word_Array;
      Count  : U32;
      Status : out U8)
   with
     Export            => True,
     Convention        => C,
     External_Name     => "tcas_cycle_ownship",
     Global            => null,
     Always_Terminates => True,
     Post              =>
       (if Status /= Status_Not_Initialized
        then Is_Ready (Ctx)
             and then Ctx.Reply_Count = 0
             and then not Ctx.Fresh)
       and then
         (if Status = Status_Bad_Argument
          then not Ctx.Own.Pressure.Valid
               and then not Ctx.Own.Radio.Valid
               and then not Ctx.Own.Rate_Valid);

   --  Parses one reply and, if it is valid, keeps its measurement for Run.
   --  Expected is the 24-bit address that was interrogated.
   procedure Add_Reply
     (Ctx      : in out Context;
      Reply    : Mp.Frame;
      Expected : U32;
      Status   : out U8)
   with
     Export            => True,
     Convention        => C,
     External_Name     => "tcas_cycle_add_reply",
     Global            => null,
     Always_Terminates => True,
     Post              =>
       (if Status /= Status_Not_Initialized then Is_Ready (Ctx))
       and then
         (if Status = Status_OK
          then Ctx.Reply_Count = Ctx'Old.Reply_Count + 1
          else Ctx.Reply_Count = Ctx'Old.Reply_Count);

   --  Runs one cycle of the core on the ownship data and the replies kept
   --  so far, then consumes both (rule R4). Elapsed_Ms is the time since
   --  the previous cycle began; a value above Time_Ms'Last is saturated.
   procedure Run
     (Ctx        : in out Context;
      Elapsed_Ms : U32;
      Status     : out U8)
   with
     Export            => True,
     Convention        => C,
     External_Name     => "tcas_cycle_run",
     Global            => null,
     Always_Terminates => True,
     Post              =>
       (if Status in Status_OK | Status_Output_Inconsistent
        then Is_Ready (Ctx)
             and then Ctx.Reply_Count = 0
             and then not Ctx.Own.Pressure.Valid
             and then not Ctx.Own.Radio.Valid
             and then not Ctx.Own.Rate_Valid)
       and then
         (if Status = Status_OK
          then Ctx.Fresh and then Ds.Output_Ok (Ctx.Output))
       and then
         (if Status = Status_Output_Inconsistent then not Ctx.Fresh);

   --  Fills the display frame for the last Run (rule R7). Any status but
   --  Status_OK means: the frame is Blank_Frame and the executive must
   --  show the FAIL annunciation.
   procedure Format
     (Ctx    : in out Context;
      Frame  : out Dp.Display_Frame;
      Status : out U8)
   with
     Export            => True,
     Convention        => C,
     External_Name     => "tcas_cycle_format",
     Global            => null,
     Always_Terminates => True,
     Post              =>
       Dp.Is_Well_Formed (Frame)
       and then (if Status /= Status_Not_Initialized then not Ctx.Fresh)
       and then (if Status /= Status_OK then Frame = Blank_Frame);

   --  Size and alignment of Context in bytes, for the boot check of the C
   --  executive (it compares them with its own buffer). The size is
   --  rounded up to a multiple of 8.
   function Context_Size return U32
   with
     SPARK_Mode    => Off,
     Export        => True,
     Convention    => C,
     External_Name => "tcas_cycle_ctx_size";

   function Context_Alignment return U32
   with
     SPARK_Mode    => Off,
     Export        => True,
     Convention    => C,
     External_Name => "tcas_cycle_ctx_align";

end Tcas.Cycle_Api;