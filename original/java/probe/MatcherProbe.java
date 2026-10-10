

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.PrintStream;
import java.util.StringTokenizer;

import common.util.BipartiteMatcher;

/**
 * Probe for optimal_formation/matching.py: runs the reconstructed common.util.BipartiteMatcher stub
 * (both tie-break modes) on weight matrices, so the Python port can be compared with it.
 *
 * stdin : K, then K blocks "n" followed by n rows of n weights (doubles), fed to setWeight(i,j,w)
 *         exactly as the reference call sites do (FormationControlSystem.java:3403-3410).
 * stdout: for each block, two lines "H m0 m1 ..." (default tie-break) and "L m0 m1 ..." (lexmin),
 *         where m[i] = getMatching()[i] = column assigned to row i.
 */
public class MatcherProbe {
	public static void main(String[] args) throws Exception {
		BufferedReader br = new BufferedReader(new InputStreamReader(System.in), 1 << 20);
		StringBuilder all = new StringBuilder();
		String line;
		while ((line = br.readLine()) != null) all.append(line).append(' ');
		StringTokenizer st = new StringTokenizer(all.toString());
		int k = Integer.parseInt(st.nextToken());
		PrintStream out = System.out;
		for (int t = 0; t < k; t++) {
			int n = Integer.parseInt(st.nextToken());
			BipartiteMatcher bm = new BipartiteMatcher(n);
			for (int i = 0; i < n; i++)
				for (int j = 0; j < n; j++) bm.setWeight(i, j, Double.parseDouble(st.nextToken()));
			System.setProperty("bipartite.tiebreak", "hungarian");
			int[] h = bm.getMatching();
			System.setProperty("bipartite.tiebreak", "lexmin");
			int[] l = bm.getMatching();
			StringBuilder sb = new StringBuilder("H");
			for (int x : h) sb.append(' ').append(x);
			sb.append("\nL");
			for (int x : l) sb.append(' ').append(x);
			out.println(sb);
		}
		System.clearProperty("bipartite.tiebreak");
	}
}
