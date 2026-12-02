package sinkcleaning.survey;

/** Small UI boundary; preview never constructs a Sunrise context. */
public interface SurveyRobot {
    SurveySession.Point read(int reference,String label) throws Exception;
    String description();
    void prepareGuiding();
    void guide() throws Exception;
    void stopGuiding();
    boolean guiding();
    String guidingStatus();
    void close() throws Exception;
    interface Factory { SurveyRobot connect(String tool) throws Exception; }
}
