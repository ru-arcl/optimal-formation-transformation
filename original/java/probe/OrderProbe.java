import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.PrintStream;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;

/**
 * Probe for optimal_formation/_java.py: runs operation sequences on the REAL
 * java.util.HashSet / java.util.HashMap and prints iteration orders, and dumps
 * java.util.Random / Math.random() outputs.
 *
 * Run under the reference configuration (docs/DESIGN.md sec. 6):
 *   java -XX:+UnlockExperimentalVMOptions -XX:hashCode=2 \
 *        --add-opens java.base/java.util=ALL-UNNAMED --add-opens java.base/java.lang=ALL-UNNAMED \
 *        -cp build OrderProbe orders < seqs.json
 *
 * Mode "orders": stdin is a JSON list of sequences
 *   {"id": int, "kind": "int"|"long"|"ident"|"hash", "map": bool, "cap": int (-1 = default ctor),
 *    "ops": [[op, ...], ...]}
 * ops: ["a", key]           HashSet.add(key)               (map: ["a", key, value] = HashMap.put)
 *      ["a", label, hash]   kind "hash": add the object with this label (created on first use with
 *                           the given hashCode(); equals stays identity)
 *      ["r", key]           remove
 *      ["c"]                clear()
 *      ["k"]                replace the set by new HashSet<>(set) (copy constructor; sets only)
 *      ["p"]                snapshot: record the current iteration order
 * kind "ident": key = label of an object that overrides neither equals nor hashCode.
 * Output: one JSON line per sequence {"id", "digest", "final", "cap", "snaps"(only with "full")}.
 * digest: h = 1125899906842597; per snapshot: for each element h = 31*h + label (map: then
 *         h = 31*h + value); then h = 31*h - 7; 64-bit wrap-around, printed signed.
 *
 * Mode "random": stdin is a JSON list of seeds; prints one JSON line per seed with the outputs of
 * new Random(seed) and of Math.random() after re-seeding its hidden generator by reflection
 * (exactly what the golden recorder does). Doubles are printed as raw IEEE-754 bits.
 *
 * Mode "identity": prints System.identityHashCode of a few fresh objects (all 1 under hashCode=2).
 */
public class OrderProbe {

	static final class Obj {
		final long label;
		final int h;
		final boolean customHash;
		Obj(long label, int h, boolean customHash) { this.label = label; this.h = h; this.customHash = customHash; }
		@Override public int hashCode() { return customHash ? h : super.hashCode(); }
		// equals NOT overridden: identity.
	}

	public static void main(String[] args) throws Exception {
		String mode = args.length > 0 ? args[0] : "orders";
		boolean full = args.length > 1 && args[1].equals("full");
		PrintStream out = new PrintStream(new java.io.FileOutputStream(java.io.FileDescriptor.out), false, "UTF-8");
		if (mode.equals("identity")) {
			StringBuilder sb = new StringBuilder("[");
			for (int i = 0; i < 5; i++) { if (i > 0) sb.append(','); sb.append(System.identityHashCode(new Object())); }
			out.println(sb.append(']'));
			out.flush();
			return;
		}
		Object input = new Json(readAll()).parse();
		if (mode.equals("random")) {
			for (Object s : (List<?>) input) out.println(randomDump(((Number) s).longValue()));
		} else {
			for (Object s : (List<?>) input) out.println(runSequence((Map<?, ?>) s, full));
		}
		out.flush();
	}

	// ------------------------------------------------------------------ orders
	@SuppressWarnings("unchecked")
	static String runSequence(Map<?, ?> spec, boolean full) throws Exception {
		long id = ((Number) spec.get("id")).longValue();
		String kind = (String) spec.get("kind");
		boolean isMap = Boolean.TRUE.equals(spec.get("map"));
		int cap = ((Number) spec.get("cap")).intValue();
		List<?> ops = (List<?>) spec.get("ops");

		Map<Object, Object> map = null;
		HashSet<Object> set = null;
		if (isMap) map = cap < 0 ? new HashMap<Object, Object>() : new HashMap<Object, Object>(cap);
		else set = cap < 0 ? new HashSet<Object>() : new HashSet<Object>(cap);
		Map<Long, Obj> objects = new HashMap<Long, Obj>();

		long digest = 1125899906842597L;
		StringBuilder snaps = new StringBuilder("[");
		boolean firstSnap = true;
		for (Object o : ops) {
			List<?> op = (List<?>) o;
			String c = (String) op.get(0);
			if (c.equals("a")) {
				Object key = key(kind, op, objects);
				if (isMap) map.put(key, ((Number) op.get(2)).longValue());
				else set.add(key);
			} else if (c.equals("r")) {
				Object key = key(kind, op, objects);
				if (isMap) map.remove(key); else set.remove(key);
			} else if (c.equals("c")) {
				if (isMap) map.clear(); else set.clear();
			} else if (c.equals("k")) {
				set = new HashSet<Object>(set);
			} else if (c.equals("p")) {
				StringBuilder sb = new StringBuilder("[");
				boolean first = true;
				Iterable<?> it = isMap ? map.entrySet() : set;
				for (Object e : it) {
					Object k = isMap ? ((Map.Entry<?, ?>) e).getKey() : e;
					long lab = label(k);
					digest = 31 * digest + lab;
					if (!first) sb.append(',');
					first = false;
					if (isMap) {
						long v = (Long) ((Map.Entry<?, ?>) e).getValue();
						digest = 31 * digest + v;
						sb.append('[').append(lab).append(',').append(v).append(']');
					} else {
						sb.append(lab);
					}
				}
				digest = 31 * digest - 7;
				if (full) {
					if (!firstSnap) snaps.append(',');
					firstSnap = false;
					snaps.append(sb).append(']');
				}
			} else {
				throw new IllegalArgumentException("bad op " + c);
			}
		}
		StringBuilder fin = new StringBuilder("[");
		boolean first = true;
		for (Object k : isMap ? map.keySet() : set) {
			if (!first) fin.append(',');
			first = false;
			fin.append(label(k));
		}
		fin.append(']');
		int tableLength = tableLength(isMap ? map : set);
		StringBuilder r = new StringBuilder();
		r.append("{\"id\":").append(id).append(",\"digest\":").append(digest)
		 .append(",\"cap\":").append(tableLength).append(",\"final\":").append(fin);
		if (full) r.append(",\"snaps\":").append(snaps).append(']');
		return r.append('}').toString();
	}

	static Object key(String kind, List<?> op, Map<Long, Obj> objects) {
		long label = ((Number) op.get(1)).longValue();
		if (kind.equals("int")) return Integer.valueOf((int) label);
		if (kind.equals("long")) return Long.valueOf(label);
		Obj obj = objects.get(label);
		if (obj == null) {
			boolean custom = kind.equals("hash");
			int h = custom ? ((Number) op.get(2)).intValue() : 0;
			obj = new Obj(label, h, custom);
			objects.put(label, obj);
		}
		return obj;
	}

	static long label(Object k) {
		if (k instanceof Integer) return (Integer) k;
		if (k instanceof Long) return (Long) k;
		return ((Obj) k).label;
	}

	/** Length of the backing table (needs --add-opens java.base/java.util=ALL-UNNAMED); -1 if unavailable. */
	static int tableLength(Object c) {
		try {
			Object m = c;
			if (c instanceof HashSet) {
				Field f = HashSet.class.getDeclaredField("map");
				f.setAccessible(true);
				m = f.get(c);
			}
			Field t = HashMap.class.getDeclaredField("table");
			t.setAccessible(true);
			Object[] tab = (Object[]) t.get(m);
			return tab == null ? 0 : tab.length;
		} catch (Exception e) {
			return -1;
		}
	}

	// ------------------------------------------------------------------ random
	static String randomDump(long seed) throws Exception {
		Random r = new Random(seed);
		StringBuilder sb = new StringBuilder();
		sb.append("{\"seed\":").append(seed);
		sb.append(",\"nextDouble\":[");
		for (int i = 0; i < 6; i++) { if (i > 0) sb.append(','); sb.append(Double.doubleToRawLongBits(r.nextDouble())); }
		sb.append("],\"nextInt\":[");
		for (int i = 0; i < 4; i++) { if (i > 0) sb.append(','); sb.append(r.nextInt()); }
		int[] bounds = {1, 2, 3, 5, 7, 16, 21, 64, 100, 1000, 1 << 30, (1 << 30) + 1, 0x7fffffff};
		sb.append("],\"nextIntBound\":[");
		for (int i = 0; i < bounds.length; i++) { if (i > 0) sb.append(','); sb.append(r.nextInt(bounds[i])); }
		sb.append("],\"nextLong\":[");
		for (int i = 0; i < 3; i++) { if (i > 0) sb.append(','); sb.append(r.nextLong()); }
		sb.append("],\"nextBoolean\":[");
		for (int i = 0; i < 3; i++) { if (i > 0) sb.append(','); sb.append(r.nextBoolean()); }
		sb.append("],\"nextFloat\":[");
		for (int i = 0; i < 3; i++) { if (i > 0) sb.append(','); sb.append(Float.floatToRawIntBits(r.nextFloat())); }
		// Math.random(), re-seeded exactly as harness.Recorder.seedMathRandom (original/java/harness) does.
		Class<?> holder = Class.forName("java.lang.Math$RandomNumberGeneratorHolder");
		Field f = holder.getDeclaredField("randomNumberGenerator");
		f.setAccessible(true);
		((Random) f.get(null)).setSeed(seed);
		sb.append("],\"mathRandom\":[");
		for (int i = 0; i < 8; i++) { if (i > 0) sb.append(','); sb.append(Double.doubleToRawLongBits(Math.random())); }
		// (int)(Math.random()*n) as used by the grid generators
		sb.append("],\"mathRandomTimes21\":[");
		for (int i = 0; i < 8; i++) { if (i > 0) sb.append(','); sb.append((int) (Math.random() * 21)); }
		return sb.append("]}").toString();
	}

	// ------------------------------------------------------------------ IO / tiny JSON parser
	static String readAll() throws Exception {
		BufferedReader br = new BufferedReader(new InputStreamReader(System.in, "UTF-8"), 1 << 16);
		StringBuilder sb = new StringBuilder();
		char[] buf = new char[1 << 16];
		int n;
		while ((n = br.read(buf)) > 0) sb.append(buf, 0, n);
		return sb.toString();
	}

	/** Minimal JSON reader (objects, arrays, strings without escapes, integers, true/false/null). */
	static final class Json {
		final String s;
		int i = 0;
		Json(String s) { this.s = s; }
		void ws() { while (i < s.length() && Character.isWhitespace(s.charAt(i))) i++; }
		Object parse() {
			ws();
			char c = s.charAt(i);
			if (c == '[') {
				i++;
				List<Object> l = new ArrayList<Object>();
				ws();
				if (s.charAt(i) == ']') { i++; return l; }
				while (true) {
					l.add(parse());
					ws();
					char d = s.charAt(i++);
					if (d == ']') return l;
					if (d != ',') throw new IllegalArgumentException("bad JSON at " + i);
				}
			}
			if (c == '{') {
				i++;
				Map<String, Object> m = new LinkedHashMap<String, Object>();
				ws();
				if (s.charAt(i) == '}') { i++; return m; }
				while (true) {
					ws();
					String k = (String) parse();
					ws();
					if (s.charAt(i++) != ':') throw new IllegalArgumentException("bad JSON at " + i);
					m.put(k, parse());
					ws();
					char d = s.charAt(i++);
					if (d == '}') return m;
					if (d != ',') throw new IllegalArgumentException("bad JSON at " + i);
				}
			}
			if (c == '"') {
				int j = s.indexOf('"', i + 1);
				String r = s.substring(i + 1, j);
				i = j + 1;
				return r;
			}
			if (s.startsWith("true", i)) { i += 4; return Boolean.TRUE; }
			if (s.startsWith("false", i)) { i += 5; return Boolean.FALSE; }
			if (s.startsWith("null", i)) { i += 4; return null; }
			int j = i;
			if (s.charAt(j) == '-') j++;
			while (j < s.length() && Character.isDigit(s.charAt(j))) j++;
			long v = Long.parseLong(s.substring(i, j));
			i = j;
			return v;
		}
	}
}
