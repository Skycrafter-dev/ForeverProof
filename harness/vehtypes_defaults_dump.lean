import Core.Engine.Vehicle.DefaultsDump
open Forever.Engine.DefaultsDump

def main : IO Unit :=
  for (n, v) in dumpDefaults do
    IO.println s!"{n} {v}"
