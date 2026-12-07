--  ===========================================================================
--  TCAS II - Traffic Alert and Collision Avoidance System
--  ===========================================================================
--  File        : tests/integration/exec_host/exec_host_main.adb
--  Module      : Host test of the cyclic executive, Ada main program
--  Language    : Ada 2012
--  Assurance   : DO-178C Software Level B (target), verification artifact
--  Partition   : host only, never part of the target image
--  Requirements: REQ-001, REQ-002, REQ-003 (placeholder IDs)
--
--  PURPOSE
--    The executive (C) calls the SPARK core (Ada) through Tcas.Cycle_Api.
--    To test that chain on the host, the Ada core must be bound and
--    elaborated by the Ada binder. The simplest way to get that right is to
--    let ADA own the main program: this procedure is the program, the GNAT
--    binder generates its start-up (including adainit), and all it does is
--    call the C function tcas_exec_test_main, which runs the Unity tests of
--    tests/integration/exec_host/test_exec.c and returns the number of
--    failed tests.
--
--  WHY THE WITH CLAUSE OF Tcas.Cycle_Api
--    No Ada code in this file calls Tcas.Cycle_Api. The C code does, through
--    the exported names tcas_cycle_*. The binder includes a unit in the
--    program only if some Ada unit WITHS it, so this with clause is what puts
--    Tcas.Cycle_Api, and through it the whole core, into the executable.
--    pragma Unreferenced only silences the warning about an unused with: it
--    does not remove the unit from the link.
--
--  EXIT STATUS
--    0 when every test passed. 1 (Failure) when at least one failed, so a
--    script or a CI job can use the program directly.
--
--  DESIGN RULES
--    R1  No logic here. All checks live in test_exec.c.
--    R2  No state. The only object is the constant Failures.
--    R3  The C function is declared with Convention C and the exact name
--        that test_exec.c exports; the build stops at link time if either
--        side is missing.
--
--  BUILD AND USE (from the project root)
--    gprbuild -P tests/integration/exec_host/exec_host.gpr
--    build/bin/exec_host_main.exe

with Ada.Command_Line;
with Interfaces.C;
with Tcas.Cycle_Api;
pragma Unreferenced (Tcas.Cycle_Api);

procedure Exec_Host_Main is

   use type Interfaces.C.int;

   --  Runs every test of test_exec.c; returns the number of failures.
   function Run_Tests return Interfaces.C.int
   with
     Import        => True,
     Convention    => C,
     External_Name => "tcas_exec_test_main";

   Failures : constant Interfaces.C.int := Run_Tests;

begin
   if Failures /= 0 then
      Ada.Command_Line.Set_Exit_Status (Ada.Command_Line.Failure);
   end if;
end Exec_Host_Main;