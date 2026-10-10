package harness;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * LIVE mode for differential tests: reads ONE JSON request (an object) or a JSON array of requests
 * from stdin and writes the record (or an array of records) in the golden format to stdout.
 *
 * <pre>
 * java -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 -Djava.awt.headless=true \
 *      --add-opens java.base/java.lang=ALL-UNNAMED --add-opens java.base/java.util=ALL-UNNAMED \
 *      -cp original/java/classes harness.Live &lt; request.json
 * </pre>
 *
 * Options: {@code --pretty} (indented output, the golden-file layout). Exit status 0 on success
 * (including runs in which the ORIGINAL code threw: that is part of the record), 2 on a bad
 * request or a harness error (message on stderr).
 */
public final class Live {
	private Live() {
	}

	@SuppressWarnings("unchecked")
	public static void main(String[] args) throws Exception {
		boolean pretty = false;
		for (String a : args) {
			if (a.equals("--pretty")) pretty = true;
			else {
				System.err.println("unknown option " + a);
				System.exit(2);
			}
		}
		PrintStream out = new PrintStream(new java.io.FileOutputStream(java.io.FileDescriptor.out), true, "UTF-8");
		String text = readAll(System.in);
		Object result;
		try {
			Object req = Json.parse(text);
			if (req instanceof List) {
				List<Object> recs = new ArrayList<Object>();
				for (Object r : (List<Object>) req) recs.add(Recorder.run((Map<String, Object>) r));
				result = recs;
			} else {
				result = Recorder.run((Map<String, Object>) req);
			}
		} catch (RuntimeException e) {
			System.err.println("harness.Live: " + e);
			e.printStackTrace();
			System.exit(2);
			return;
		}
		out.print(pretty ? Json.pretty(result) : Json.compact(result) + "\n");
		out.flush();
		// Swing classes (JTextArea) may have started non-daemon threads in some JDKs.
		System.exit(0);
	}

	static String readAll(InputStream in) throws java.io.IOException {
		ByteArrayOutputStream b = new ByteArrayOutputStream();
		byte[] buf = new byte[65536];
		int n;
		while ((n = in.read(buf)) > 0) b.write(buf, 0, n);
		return new String(b.toByteArray(), StandardCharsets.UTF_8);
	}
}
