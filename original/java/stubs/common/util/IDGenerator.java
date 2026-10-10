package common.util;

/**
 * STUB for the lost common.util.IDGenerator.
 * Call sites: src/projects/formation/system/GlobalConstants.java:23 (new IDGenerator()),
 * src/projects/formation/system/Path.java:12 (getNextId() -> int field Path.id),
 * src/projects/formation/system/Robot.java:14-15 (idgen.getNextId() passed as int id).
 * Assumption (unknown in original): ids start at 0 and increase by 1 per call.
 * Path.id is only used in diagnostic println output (FormationControlSystem.java:3153, 3188).
 */
public class IDGenerator {
	private int next = 0;

	public IDGenerator() {
	}

	public synchronized int getNextId() {
		return next++;
	}
}
