#include "Transponder.h"
#include "chrono_thirdparty/filesystem/path.h"


namespace chrono {
namespace vehicle {
Transponder::Transponder(std::string trackname, ChQuaterniond terrainRot)
    : trackName(trackname) {
    // MP LETTORE LINEE per lap time e pf

    std::cout << "Creating Transponder\n";
    std::string basePathL =  + "vehicle/terrain\\";
    std::string fileNameL = "\\line.txt";
    std::string finalPathL = basePathL + trackName + fileNameL;
    std::string textpath = GetChronoDataFile(finalPathL);
    std::cout << textpath << std::endl;
    linePts = leggiTraiettoria(textpath, hasTP);
    
    for (int i = 0; i < linePts.size(); i++) {
        linePts[i] = terrainRot.Rotate(linePts[i]);
    }
    if (hasTP == false)
        return;
    
    

    // vis = vis_irr;

    std::cout << "Transponder Creato.\n";
};

void Transponder::Syncronize(double time) {


}
std::vector<chrono::ChVector3d> Transponder::leggiTraiettoria(std::string txtPath, bool& lineFound) {
    // leggi la mappa

    std::string line;
    float word;

    std::ifstream inFile((txtPath));  // leggi il percorso del file

    // Verifica se il file è stato aperto correttamente
    if (!inFile) {
        std::cout << "transponder disattivato \n";
        lineFound = false;
        return {};  // Esci dalla funzione e restituisci un vettore vuoto
    }

    std::cout << "path ok\n";

    // create a 2D vector that will store the read information
    std::vector<chrono::ChVector3d> vecLine;

    std::cout << "vector ok\n";

    if (inFile) {  // read line by line
        // std::cout << "a\n";
        while (std::getline(inFile, line)) {
            std::stringstream ss(line);
            std::string field;
            std::vector<double> values;

            while (std::getline(ss, field, ',')) {
                values.push_back(std::stod(field));
            }

            if (values.size() == 3) {
                chrono::ChVector3d tempVec(
                    //values[1],      // y
                    //-values[0],     // -x
                    //values[2]       // z
                    values[0],      // y
                    values[1],     // -x
                    values[2]       // z
                );
                vecLine.emplace_back(tempVec);
            }
        }

    }
    inFile.close();    

    lineFound = true;
    tangentVector = vecLine[1] - vecLine[0];

    std::cout << "num punti: " << vecLine.size() << "\n";

    return vecLine;  // dai i valori a map!!
};


bool Transponder::CalcPointOnLine(ChVector3d& pos) {
    const int N = static_cast<int>(linePts.size());
    const int MaxIter = static_cast<int>(linePts.size());

    // Helper per wrapping di indici su [0, N)
    auto wrap = [N](int idx) {
        idx %= N;
        if (idx < 0)
            idx += N;
        return idx;
    };
    int counter = 0;
    while (true) {
        if (counter == MaxIter) {
            return false;
        }
        counter++;

        // Wrap indici
        previousPointIndex = wrap(previousPointIndex);
        nextPointIdx = wrap(previousPointIndex + 1);

        const ChVector3d A = linePts[previousPointIndex];
        const ChVector3d B = linePts[nextPointIdx];
        const ChVector3d AB = B - A;
        const double ab2 = AB.Length2();

        // Segmento degenere: salta al successivo e riprova al prossimo step
        constexpr double kEps2 = 1e-12;
        if (ab2 < kEps2) {
            previousPointIndex = wrap(previousPointIndex + 1);
            nextPointIdx = wrap(previousPointIndex + 1);
            continue;
        }

        const ChVector3d AP = pos - A;
        const double t = AP.Dot(AB) / ab2;  // parametro di proiezione [0 1] 
        bool found = false;

        if (t * t_prev < 0) {
            // Se t e t_prev hanno segni opposti non devo cercare altrove, ma considero il vertice corrispondente
            // Se t < 0 allora prendo il vertice ad indice previousPointIndex

            if (t < 0) {
                trackPosition = ((float)previousPointIndex) / ((float)N);
                actualPointOnLine = linePts[previousPointIndex];
                tangentVector = (linePts[nextPointIdx] - linePts[previousPointIndex]);
                found = true;
            }
        }
        t_prev = t;

        if (found)
            return found;

        if (t < 0.0) {
            // proiezione prima di A -> vado al segmento precedente
            previousPointIndex = wrap(previousPointIndex - 1);
            nextPointIdx = wrap(previousPointIndex + 1);
        }
        if (t <= 1.0) {
            // proiezione interna al segmento corrente 
            

            trackPosition = ((float)previousPointIndex + t) / ((float)N);
            actualPointOnLine = linePts[previousPointIndex] + t * (linePts[nextPointIdx] - linePts[previousPointIndex]);
            tangentVector = (linePts[nextPointIdx] - linePts[previousPointIndex]);

            return true;
        }

        // t > 1.0 - proiezione oltre B - vado al segmento successivo
        previousPointIndex = wrap(previousPointIndex + 1);
        nextPointIdx = wrap(previousPointIndex + 1);
        
    
    }
    
}



}  // namespace vehicle
}  // namespace chrono