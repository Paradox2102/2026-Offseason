package frc.robot.ds;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.List;
import org.junit.jupiter.api.Test;

class MatchOptionsTest {
    @Test
    void stepsStartAtTheDefaultAndWrap() {
        assertEquals(List.of("2.5", "3", "3.5", "4", "4.5", "5", "1", "1.5", "2"), MatchOptions.steps(1, 5, 0.5, 2.5));
    }

    @Test
    void delayStartsAtZero() {
        var delay = MatchOptions.steps(0, 5, 0.5, 0);
        assertEquals("0", delay.get(0));
        assertEquals(11, delay.size());
        assertEquals("5", delay.get(10));
    }
}
