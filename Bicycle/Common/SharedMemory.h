#ifndef SHAREDMEMORY_H
#define SHAREDMEMORY_H
#include <windows.h>
#include <iostream>
#include <cstring> // Per memset, memcpy
#include <vector> 

class SharedMemory {
/// <summary>
///     -------------------------------------------------------------------
/// 
///     Crea o apre una memoria condivisa con accesso lettura e scrittura. 
///     Buona norma usare le shared memory in una sola direzione!
/// 
///     -------------------------------------------------------------------
///     Metodo void write(uint32_t packetId, const T& data) 
///     scrive nell'ordine: packetID, struct, packet id.
///     genera eccezione se dimensione della memoria non è sufficiente
///     -------------------------------------------------------------------
/// 
///     Read legge da una memoria strutturata come sopra. 
///     Ritorna vero se i dati hanno packetID iniziale e finale uguali (meccanismo simil mutex)
///     -------------------------------------------------------------------
///     
///     clearMemory() scrive zeri sulla memoria 
///     -------------------------------------------------------------------
///      
/// </summary>
private:
    HANDLE hMapFile;
    char* ptr;
    size_t memorySize;

public:
    // Crea o apre la memoria condivisa
    SharedMemory(const std::string& name, size_t size) : hMapFile(nullptr), ptr(nullptr), memorySize(size) {
        // Tenta di creare la memoria condivisa
        hMapFile = CreateFileMapping(
            INVALID_HANDLE_VALUE,   // Nessun file fisico
            NULL,                  // Sicurezza di default
            PAGE_READWRITE,        // Accesso in lettura e scrittura
            0,                     // Dimensione alta (non usata qui)
            static_cast<DWORD>(size), // Dimensione bassa
            name.c_str()           // Nome della memoria condivisa
        );

        if (!hMapFile) {
            throw std::runtime_error("Errore nella creazione/apertura della memoria condivisa: " + GetLastError());
        }

        // Mappa la memoria condivisa nel processo corrente
        ptr = static_cast<char*>(MapViewOfFile(
            hMapFile,
            FILE_MAP_ALL_ACCESS,
            0,
            0,
            size
        ));

        if (!ptr) {
            CloseHandle(hMapFile);
            throw std::runtime_error("Errore nella mappatura della memoria condivisa: " + GetLastError());
        }
    }
    // Distruttore rilascia le risorse
    ~SharedMemory() {
        if (ptr) UnmapViewOfFile(ptr);
        if (hMapFile) CloseHandle(hMapFile);
    }

    // Metodo per scrivere nella memoria condivisa, inserisce packetId ad inizio e fine 
    template <typename T>
    void write(uint32_t packetId, const T& data) {
        size_t dataSize = sizeof(T);
        size_t offset = 0;

        if (dataSize + 2 * sizeof(packetId) > memorySize) {
            throw std::runtime_error("Dati troppo grandi per la memoria condivisa.");
        }

        // Scrive il packet ID all'inizio
        std::memcpy(ptr, &packetId, sizeof(packetId));
        offset += sizeof(packetId);

        // Scrive i dati dopo il packet ID
        std::memcpy(ptr + offset, &data, dataSize);

        offset += dataSize;

        // Scrive il packet ID alla fine
        std::memcpy(ptr + offset, &packetId, sizeof(packetId));
        
        

    }

    // Metodo per leggere dalla memoria condivisa
    template <typename T>
    bool read(uint32_t& packetId, T& data) {
        // Legge il packet ID all'inizio
        uint32_t startPacketId;

        std::memcpy(&startPacketId, ptr, sizeof(startPacketId));

        size_t dataSize = sizeof(T);

        // Legge i dati nel mezzo
        std::memcpy(&data, ptr + sizeof(packetId), dataSize);

        // Legge il packet ID alla fine
        uint32_t endPacketId;
        std::memcpy(&endPacketId, ptr + dataSize + sizeof(startPacketId), sizeof(endPacketId));

        // Verifica che i due packet ID siano uguali
        if (startPacketId != endPacketId) {
            return false;
        }

        packetId = startPacketId;
        return true;
    }

    // Metodo per azzerare la memoria
    void clearMemory() {
        std::memset(ptr, 0, memorySize);
    }
};


#endif // SHAREDMEMORY_H
