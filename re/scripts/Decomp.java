// Decompile functions at given addresses (no prior analysis needed). Args: OUTDIR ADDR...
import ghidra.app.script.GhidraScript;
import ghidra.app.decompiler.*;
import ghidra.program.model.address.Address;
import ghidra.program.model.listing.Function;
import java.io.*;

public class Decomp extends GhidraScript {
    @Override
    public void run() throws Exception {
        String[] a = getScriptArgs();
        DecompInterface d = new DecompInterface();
        d.openProgram(currentProgram);
        for (int i = 1; i < a.length; i++) {
            Address ad = toAddr(a[i]);
            disassemble(ad);
            Function f = getFunctionAt(ad);
            if (f == null) f = createFunction(ad, null);
            String body;
            if (f == null) body = "// could not create function at " + a[i];
            else {
                DecompileResults r = d.decompileFunction(f, 120, monitor);
                body = r.decompileCompleted() ? r.getDecompiledFunction().getC() : "// failed: " + r.getErrorMessage();
            }
            try (PrintWriter w = new PrintWriter(new File(a[0], a[i] + ".c"))) { w.println(body); }
            println("done " + a[i]);
        }
    }
}
