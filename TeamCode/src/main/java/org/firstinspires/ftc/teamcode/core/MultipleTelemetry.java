package org.firstinspires.ftc.teamcode.core;

import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.robotcore.external.Func;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Objects;

/**
 * Sends telemetry to Driver Hub and Panels. Keep the SDK telemetry as the first delegate.
 * Items, lines, actions, and settings are owned by Driver Hub; Panels receives immediate
 * writes (its FTC adapter does not implement mutable items, retained lines, or actions).
 */
public final class MultipleTelemetry implements Telemetry {
    private final Telemetry driverHub;
    private final Telemetry panels;

    public MultipleTelemetry(Telemetry driverHub) {
        this(driverHub, PanelsTelemetry.INSTANCE.getFtcTelemetry());
    }

    public MultipleTelemetry(Telemetry driverHub, Telemetry panels) {
        this.driverHub = Objects.requireNonNull(driverHub, "Driver Hub telemetry");
        this.panels = Objects.requireNonNull(panels, "Panels telemetry");
        if (driverHub == panels)
            throw new IllegalArgumentException("Telemetry destinations must differ");
    }

    @Override
    public Item addData(String caption, String format, Object... args) {
        panels.addData(caption, format, args);
        return driverHub.addData(caption, format, args);
    }

    @Override
    public Item addData(String caption, Object value) {
        panels.addData(caption, value);
        return driverHub.addData(caption, value);
    }

    @Override
    public <T> Item addData(String caption, Func<T> producer) {
        panels.addData(caption, producer);
        return driverHub.addData(caption, producer);
    }

    @Override
    public <T> Item addData(String caption, String format, Func<T> producer) {
        panels.addData(caption, format, producer);
        return driverHub.addData(caption, format, producer);
    }

    @Override
    public Line addLine() {
        panels.addLine();
        return driverHub.addLine();
    }

    @Override
    public Line addLine(String caption) {
        panels.addLine(caption);
        return driverHub.addLine(caption);
    }

    @Override
    public boolean update() {
        // Do not short-circuit: each destination has its own transmission interval.
        boolean driverUpdated = driverHub.update();
        boolean panelsUpdated = panels.update();
        return driverUpdated || panelsUpdated;
    }

    @Override
    public void clear() {
        driverHub.clear();
        panels.clear();
    }
    @Override
    public void clearAll() {
        driverHub.clearAll();
        panels.clearAll();
    }
    @Override
    public boolean removeItem(Item item) {
        return driverHub.removeItem(item);
    }
    @Override
    public boolean removeLine(Line line) {
        return driverHub.removeLine(line);
    }
    @Override
    public Object addAction(Runnable action) {
        return driverHub.addAction(action);
    }
    @Override
    public boolean removeAction(Object token) {
        return driverHub.removeAction(token);
    }
    @Override
    public void speak(String text) {
        driverHub.speak(text);
    }
    @Override
    public void speak(String text, String language, String country) {
        driverHub.speak(text, language, country);
    }

    @Override
    public boolean isAutoClear() {
        return driverHub.isAutoClear();
    }
    @Override
    public void setAutoClear(boolean value) {
        driverHub.setAutoClear(value);
        panels.setAutoClear(value);
    }

    @Override
    public int getMsTransmissionInterval() {
        return driverHub.getMsTransmissionInterval();
    }
    @Override
    public void setMsTransmissionInterval(int milliseconds) {
        driverHub.setMsTransmissionInterval(milliseconds);
        panels.setMsTransmissionInterval(milliseconds);
    }

    @Override
    public String getItemSeparator() {
        return driverHub.getItemSeparator();
    }
    @Override
    public void setItemSeparator(String separator) {
        driverHub.setItemSeparator(separator);
        panels.setItemSeparator(separator);
    }

    @Override
    public String getCaptionValueSeparator() {
        return driverHub.getCaptionValueSeparator();
    }
    @Override
    public void setCaptionValueSeparator(String separator) {
        driverHub.setCaptionValueSeparator(separator);
        panels.setCaptionValueSeparator(separator);
    }

    @Override
    public void setDisplayFormat(DisplayFormat format) {
        driverHub.setDisplayFormat(format);
        panels.setDisplayFormat(format);
    }

    @Override
    public void setNumDecimalPlaces(int min, int max) {
        driverHub.setNumDecimalPlaces(min, max);
        panels.setNumDecimalPlaces(min, max);
    }

    @Override
    public Log log() {
        Log log = driverHub.log();
        return new Log() {
            @Override
            public int getCapacity() {
                return log.getCapacity();
            }
            @Override
            public void setCapacity(int capacity) {
                log.setCapacity(capacity);
            }
            @Override
            public DisplayOrder getDisplayOrder() {
                return log.getDisplayOrder();
            }
            @Override
            public void setDisplayOrder(DisplayOrder order) {
                log.setDisplayOrder(order);
            }
            @Override
            public void add(String entry) {
                log.add(entry);
                panels.addLine(entry);
            }
            @Override
            public void add(String format, Object... args) {
                log.add(format, args);
                panels.addLine(String.format(format, args));
            }
            @Override
            public void clear() {
                log.clear();
            }
        };
    }
}
