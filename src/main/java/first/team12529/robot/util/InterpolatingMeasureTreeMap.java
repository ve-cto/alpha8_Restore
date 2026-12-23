package first.team12529.robot.util;

import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.math.interpolation.Interpolator;
import org.wpilib.math.interpolation.InverseInterpolator;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

public class InterpolatingMeasureTreeMap<K extends Unit, V extends Unit> extends InterpolatingTreeMap<Measure<K>, Measure<V>> {
    public InterpolatingMeasureTreeMap() {
        super(
            (a, b, target) -> {
                var span = b.minus(a);
                return span.baseUnitMagnitude() <= 0
                        ? 0.0
                        : target.minus(a).baseUnitMagnitude() / span.baseUnitMagnitude();
            },
            (a, b, alpha) -> a.plus(b.minus(a).times(Math.clamp(alpha, 0.0, 1.0))));
    }
}
