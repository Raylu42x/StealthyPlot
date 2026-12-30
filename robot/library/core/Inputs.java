package stealthyplot.core;

import java.util.List;

/**
 * The values typed into a block's boxes.
 *
 * @param held true when the plan holds the action over part of a drive and will stop it itself
 */
public record Inputs(List<Object> values, boolean held) {
    public Inputs(List<Object> values) { this(values, false); }
    private Object get(int i) { return i < values.size() ? values.get(i) : null; }
    public double number(int i) { return get(i) instanceof Number n ? n.doubleValue() : 0; }
    public int integer(int i) { return (int) Math.round(number(i)); }
    public boolean flag(int i) { return Boolean.TRUE.equals(get(i)); }
    public String text(int i) { return get(i) == null ? "" : String.valueOf(get(i)); }
}
