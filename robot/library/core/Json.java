package stealthyplot.core;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** Small JSON reader and writer, so the library needs nothing installed. */
public final class Json {
    private final String s;
    private int i;

    private Json(String s) { this.s = s; }

    /** Objects become Map, arrays List, numbers Double. */
    public static Object parse(String text) {
        Json j = new Json(text);
        Object v = j.value();
        j.space();
        if (j.i != text.length()) throw j.bad("extra text after the end");
        return v;
    }

    /** Writes maps, lists, numbers, booleans, text and null. Numbers are rounded to 3 digits after the point. */
    public static String write(Object o) { StringBuilder b = new StringBuilder(); put(b, o); return b.toString(); }
    private static void put(StringBuilder b, Object o) {
        if (o instanceof Map<?, ?> m) {
            char c = '{';
            for (Map.Entry<?, ?> e : m.entrySet()) { b.append(c); put(b, String.valueOf(e.getKey())); b.append(':'); put(b, e.getValue()); c = ','; }
            b.append(m.isEmpty() ? "{}" : "}");
        } else if (o instanceof List<?> l) {
            char c = '[';
            for (Object v : l) { b.append(c); put(b, v); c = ','; }
            b.append(l.isEmpty() ? "[]" : "]");
        } else if (o instanceof Number n) {
            double d = n.doubleValue();
            if (!Double.isFinite(d)) { b.append("null"); return; }
            double r = Math.abs(d) < 1e12 ? Math.round(d * 1000) / 1000.0 : d;
            if (r == Math.rint(r) && Math.abs(r) < 1e15) b.append((long) r); else b.append(r);
        } else if (o == null || o instanceof Boolean) b.append(o);
        else {
            b.append('"');
            for (char c : o.toString().toCharArray()) {
                if (c == '"' || c == '\\') b.append('\\').append(c);
                else if (c < ' ') b.append(String.format("\\u%04x", (int) c));
                else b.append(c);
            }
            b.append('"');
        }
    }

    private IllegalArgumentException bad(String why) { return new IllegalArgumentException("Bad JSON at character " + i + ": " + why); }
    private void space() { while (i < s.length() && Character.isWhitespace(s.charAt(i))) i++; }
    private char peek() { space(); if (i >= s.length()) throw bad("it ends early"); return s.charAt(i); }
    private void eat(char c) { if (peek() != c) throw bad("expected " + c); i++; }

    private Object value() {
        char c = peek();
        if (c == '{') {
            Map<String, Object> m = new LinkedHashMap<>();
            i++;
            if (peek() == '}') { i++; return m; }
            while (true) {
                peek();
                String k = string();
                eat(':');
                m.put(k, value());
                if (peek() == ',') { i++; continue; }
                eat('}');
                return m;
            }
        }
        if (c == '[') {
            List<Object> l = new ArrayList<>();
            i++;
            if (peek() == ']') { i++; return l; }
            while (true) {
                l.add(value());
                if (peek() == ',') { i++; continue; }
                eat(']');
                return l;
            }
        }
        if (c == '"') return string();
        for (String w : new String[] {"true", "false", "null"}) {
            if (s.startsWith(w, i)) { i += w.length(); return w.equals("null") ? null : (Object) w.equals("true"); }
        }
        int a = i;
        while (i < s.length() && "+-0123456789.eE".indexOf(s.charAt(i)) >= 0) i++;
        if (a == i) throw bad("unexpected " + c);
        try { return Double.valueOf(s.substring(a, i)); } catch (NumberFormatException e) { throw bad("not a number"); }
    }

    private String string() {
        eat('"');
        StringBuilder b = new StringBuilder();
        while (true) {
            if (i >= s.length()) throw bad("text without an end quote");
            char c = s.charAt(i++);
            if (c == '"') return b.toString();
            if (c != '\\') { b.append(c); continue; }
            if (i >= s.length()) throw bad("text without an end quote");
            c = s.charAt(i++);
            switch (c) {
                case 'n' -> b.append('\n');
                case 't' -> b.append('\t');
                case 'r' -> b.append('\r');
                case 'b' -> b.append('\b');
                case 'f' -> b.append('\f');
                case 'u' -> {
                    if (i + 4 > s.length()) throw bad("short \\u code");
                    b.append((char) Integer.parseInt(s.substring(i, i + 4), 16));
                    i += 4;
                }
                default -> b.append(c);
            }
        }
    }
}
