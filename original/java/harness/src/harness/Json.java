package harness;

import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Minimal JSON support for the golden recorder (no third-party libraries).
 *
 * <p>Parsing maps JSON to {@code LinkedHashMap<String,Object>}, {@code ArrayList<Object>},
 * {@code Long} (integers), {@code Double} (other numbers), {@code String}, {@code Boolean} and
 * {@code null}.
 *
 * <p>Writing is deterministic: object keys keep insertion order, integers are written without a
 * decimal point, and arrays whose elements are all scalars are written on one line. Values may be
 * {@code Map}, {@code List}, {@code int[]}, {@code int[][]}, {@code String}, {@code Number},
 * {@code Boolean} or {@code null}.
 *
 * <p>{@link #compact(Object)} produces the same text as Python's
 * {@code json.dumps(value, separators=(",", ":"))} for the value types used in checksums (nested
 * lists of ints and ASCII strings); {@link #sha256(Object)} hashes that text (UTF-8).
 */
public final class Json {
	private Json() {
	}

	// ------------------------------------------------------------------ parsing

	public static Object parse(String text) {
		Parser p = new Parser(text);
		p.ws();
		Object v = p.value();
		p.ws();
		if (p.i != text.length()) throw new IllegalArgumentException("trailing characters at " + p.i);
		return v;
	}

	private static final class Parser {
		final String s;
		int i = 0;

		Parser(String s) {
			this.s = s;
		}

		void ws() {
			while (i < s.length() && Character.isWhitespace(s.charAt(i))) i++;
		}

		IllegalArgumentException err(String m) {
			return new IllegalArgumentException("JSON: " + m + " at offset " + i);
		}

		Object value() {
			if (i >= s.length()) throw err("unexpected end");
			char c = s.charAt(i);
			if (c == '{') return object();
			if (c == '[') return array();
			if (c == '"') return string();
			if (s.startsWith("true", i)) { i += 4; return Boolean.TRUE; }
			if (s.startsWith("false", i)) { i += 5; return Boolean.FALSE; }
			if (s.startsWith("null", i)) { i += 4; return null; }
			return number();
		}

		Map<String, Object> object() {
			Map<String, Object> m = new LinkedHashMap<String, Object>();
			i++;
			ws();
			if (s.charAt(i) == '}') { i++; return m; }
			while (true) {
				ws();
				if (s.charAt(i) != '"') throw err("expected key");
				String k = string();
				ws();
				if (s.charAt(i) != ':') throw err("expected ':'");
				i++;
				ws();
				m.put(k, value());
				ws();
				char c = s.charAt(i++);
				if (c == '}') return m;
				if (c != ',') throw err("expected ',' or '}'");
			}
		}

		List<Object> array() {
			List<Object> a = new ArrayList<Object>();
			i++;
			ws();
			if (s.charAt(i) == ']') { i++; return a; }
			while (true) {
				ws();
				a.add(value());
				ws();
				char c = s.charAt(i++);
				if (c == ']') return a;
				if (c != ',') throw err("expected ',' or ']'");
			}
		}

		String string() {
			StringBuilder b = new StringBuilder();
			i++;
			while (true) {
				char c = s.charAt(i++);
				if (c == '"') return b.toString();
				if (c == '\\') {
					char e = s.charAt(i++);
					switch (e) {
					case '"': b.append('"'); break;
					case '\\': b.append('\\'); break;
					case '/': b.append('/'); break;
					case 'b': b.append('\b'); break;
					case 'f': b.append('\f'); break;
					case 'n': b.append('\n'); break;
					case 'r': b.append('\r'); break;
					case 't': b.append('\t'); break;
					case 'u': b.append((char) Integer.parseInt(s.substring(i, i + 4), 16)); i += 4; break;
					default: throw err("bad escape");
					}
				} else {
					b.append(c);
				}
			}
		}

		Object number() {
			int st = i;
			while (i < s.length() && "+-0123456789.eE".indexOf(s.charAt(i)) >= 0) i++;
			String t = s.substring(st, i);
			if (t.isEmpty()) throw err("unexpected character '" + s.charAt(st) + "'");
			if (t.indexOf('.') < 0 && t.indexOf('e') < 0 && t.indexOf('E') < 0) return Long.parseLong(t);
			return Double.parseDouble(t);
		}
	}

	// ------------------------------------------------------------------ writing

	/** Compact single-line JSON (Python {@code separators=(",", ":")}). */
	public static String compact(Object v) {
		StringBuilder b = new StringBuilder();
		write(b, v, -1, 0);
		return b.toString();
	}

	/** Indented JSON; arrays of scalars stay on one line. Ends with a newline. */
	public static String pretty(Object v) {
		StringBuilder b = new StringBuilder();
		write(b, v, 1, 0);
		b.append('\n');
		return b.toString();
	}

	public static String sha256(Object v) {
		try {
			MessageDigest md = MessageDigest.getInstance("SHA-256");
			byte[] d = md.digest(compact(v).getBytes(StandardCharsets.UTF_8));
			StringBuilder b = new StringBuilder();
			for (byte x : d) b.append(String.format("%02x", x & 0xff));
			return b.toString();
		} catch (Exception e) {
			throw new IllegalStateException(e);
		}
	}

	private static boolean isScalar(Object v) {
		return v == null || v instanceof String || v instanceof Number || v instanceof Boolean;
	}

	private static boolean allScalar(List<?> l) {
		for (Object o : l) if (!isScalar(o)) return false;
		return true;
	}

	private static void nl(StringBuilder b, int indent, int depth) {
		b.append('\n');
		for (int k = 0; k < indent * depth; k++) b.append(' ');
	}

	@SuppressWarnings("unchecked")
	private static void write(StringBuilder b, Object v, int indent, int depth) {
		if (v instanceof int[]) {
			int[] a = (int[]) v;
			List<Object> l = new ArrayList<Object>(a.length);
			for (int x : a) l.add(x);
			v = l;
		} else if (v instanceof Object[]) {
			// int[][], int[][][], Object[]: written as nested arrays
			List<Object> l = new ArrayList<Object>();
			for (Object a : (Object[]) v) l.add(a);
			v = l;
		}
		if (v == null) {
			b.append("null");
		} else if (v instanceof String) {
			str(b, (String) v);
		} else if (v instanceof Boolean) {
			b.append(v.toString());
		} else if (v instanceof Double || v instanceof Float) {
			double d = ((Number) v).doubleValue();
			if (d == Math.rint(d) && Math.abs(d) < 1e15) b.append((long) d).append(".0");
			else b.append(Double.toString(d));
		} else if (v instanceof Number) {
			b.append(((Number) v).longValue());
		} else if (v instanceof Map) {
			Map<String, Object> m = (Map<String, Object>) v;
			b.append('{');
			Iterator<Map.Entry<String, Object>> it = m.entrySet().iterator();
			boolean first = true;
			while (it.hasNext()) {
				Map.Entry<String, Object> e = it.next();
				if (!first) b.append(',');
				first = false;
				if (indent > 0) nl(b, indent, depth + 1);
				str(b, e.getKey());
				b.append(indent > 0 ? ": " : ":");
				write(b, e.getValue(), indent, depth + 1);
			}
			if (indent > 0 && !m.isEmpty()) nl(b, indent, depth);
			b.append('}');
		} else if (v instanceof List) {
			List<Object> l = (List<Object>) v;
			boolean flat = indent <= 0 || allScalar(l);
			b.append('[');
			for (int k = 0; k < l.size(); k++) {
				if (k > 0) b.append(",");
				if (!flat) nl(b, indent, depth + 1);
				// Nested arrays below the first nesting level are written on one line.
				Object e = l.get(k);
				write(b, e, flat ? -1 : (isNestedScalarList(e) ? -1 : indent), depth + 1);
			}
			if (!flat && !l.isEmpty()) nl(b, indent, depth);
			b.append(']');
		} else {
			throw new IllegalArgumentException("cannot write " + v.getClass());
		}
	}

	/** int[], or a List of scalars / int[] / Lists of scalars: written compactly on one line. */
	private static boolean isNestedScalarList(Object e) {
		if (e instanceof int[] || e instanceof int[][]) return true;
		if (e instanceof Object[]) return isNestedScalarList(java.util.Arrays.asList((Object[]) e));
		if (!(e instanceof List)) return false;
		for (Object o : (List<?>) e) {
			if (isScalar(o) || o instanceof int[]) continue;
			if (o instanceof List && allScalar((List<?>) o)) continue;
			return false;
		}
		return true;
	}

	private static void str(StringBuilder b, String s) {
		b.append('"');
		for (int k = 0; k < s.length(); k++) {
			char c = s.charAt(k);
			switch (c) {
			case '"': b.append("\\\""); break;
			case '\\': b.append("\\\\"); break;
			case '\n': b.append("\\n"); break;
			case '\r': b.append("\\r"); break;
			case '\t': b.append("\\t"); break;
			case '\b': b.append("\\b"); break;
			case '\f': b.append("\\f"); break;
			default:
				if (c < 0x20 || c > 0x7f) b.append(String.format("\\u%04x", (int) c));
				else b.append(c);
			}
		}
		b.append('"');
	}
}
