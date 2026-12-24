package first.team12529.robot.util;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.math.interpolation.InterpolatingTreeMap;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

public class InterpolatingMeasureTreeMap<K extends Unit, V extends Unit> extends InterpolatingTreeMap<Measure<K>, Measure<V>> {
    
    /**
    * Create a new InterpolatingMeasureTreeMap.
    * Tree maps use Linear Interpolation to estimate values between a range of known values. 
    * <p>Example of use:
    *
    * <pre><code>
    * InterpolatingMeasureTreeMap&lt;DistanceUnit, AngleUnit&gt; table = new InterpolatingMeasureTreeMap&lt;&gt;();
    * table.put(Meters.of(0), Degrees.of(0));
    * table.put(Meters.of(1), Degrees.of(45));
    * table.put(Meters.of(2), Degrees.of(90));
    * // ...
    * Angle result = table.get(Meters.of(1.5)); // Returns Degrees.of(67.5)
    * </code></pre>
    */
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
